#include "bcn_manipulation/compute_grasp_poses_action_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace bcn_manipulation
{
    namespace
    {
        /// Below this distance from the z axis the yaw towards the object is undefined [m].
        constexpr double kMinRadialDistance = 1e-3;
        /// Extra wait for an IK response on top of the solver timeout.
        constexpr std::chrono::seconds kIkCallMargin{1};

        bool is_finite(const geometry_msgs::msg::Point & p)
        {
            return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
        }
    } // namespace

    ComputeGraspPoses::ComputeGraspPoses(const rclcpp::NodeOptions & options)
    : rclcpp::Node("compute_grasp_poses", options)
    {
        action_name_ = declare_parameter<std::string>("action_name", "compute_grasp_poses");
        tip_frame_ = declare_parameter<std::string>("tip_frame", "gripper_base");
        tool_frame_ = declare_parameter<std::string>("tool_frame", "tool0");
        planning_group_ = declare_parameter<std::string>("planning_group", "arm");
        const auto ik_service = declare_parameter<std::string>("ik_service", "/compute_ik");
        grasp_depth_ = declare_parameter<double>("grasp_depth", 0.03);
        min_grasp_height_ = declare_parameter<double>("min_grasp_height", 0.01);
        approach_distance_ = declare_parameter<double>("approach_distance", 0.10);
        lift_distance_ = declare_parameter<double>("lift_distance", 0.10);
        ik_timeout_ = declare_parameter<double>("ik_timeout", 0.1);
        tilt_angles_ = declare_parameter<std::vector<double>>(
            "tilt_angles", {0.0, 0.2618, -0.2618, 0.5236, -0.5236, 0.7854, -0.7854, 1.0472});

        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        ik_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        ik_client_ = create_client<moveit_msgs::srv::GetPositionIK>(ik_service, rclcpp::ServicesQoS(), ik_group_);

        action_server_ = rclcpp_action::create_server<ComputeGraspPosesAction>(
            this, action_name_,
            [](const rclcpp_action::GoalUUID &, std::shared_ptr<const ComputeGraspPosesAction::Goal>) {
                return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
            },
            [](const ComputeGraspPosesGoalHandle) { return rclcpp_action::CancelResponse::ACCEPT; },
            [this](const ComputeGraspPosesGoalHandle goal_handle) { handle_accepted(goal_handle); });
        RCLCPP_INFO(get_logger(), "Serving %s", action_name_.c_str());
    }

    void ComputeGraspPoses::handle_accepted(const ComputeGraspPosesGoalHandle goal_handle)
    {
        std::thread{[this, goal_handle]() { execute(goal_handle); }}.detach();
    }

    void ComputeGraspPoses::execute(const ComputeGraspPosesGoalHandle goal_handle)
    {
        const auto goal = goal_handle->get_goal();
        auto result = std::make_shared<ComputeGraspPosesAction::Result>();
        const auto fail = [&](const std::string & message) {
            RCLCPP_ERROR(get_logger(), "%s", message.c_str());
            result->success = false;
            result->message = message;
            goal_handle->abort(result);
        };

        const auto & centre = goal->object_pose.pose.position;
        const auto & size = goal->object_size;
        if (!is_finite(centre) || !std::isfinite(size.z) || size.z <= 0.0) {
            return fail("Invalid object box");
        }
        if (std::hypot(centre.x, centre.y) < kMinRadialDistance) {
            return fail("Object on the arm's z axis: no yaw to grasp it with");
        }
        const auto tip_to_tool = lookup_tip_to_tool();
        if (!tip_to_tool) {
            return fail("No transform from '" + tip_frame_ + "' to '" + tool_frame_ + "'");
        }
        if (!ik_client_->wait_for_service(std::chrono::seconds(1))) {
            return fail("IK service '" + std::string(ik_client_->get_service_name()) + "' is not available");
        }

        const double yaw = std::atan2(centre.y, centre.x);
        const double grasp_height = std::max(centre.z + size.z / 2.0 - grasp_depth_, min_grasp_height_);
        const tf2::Vector3 object_centre(centre.x, centre.y, centre.z);
        const auto & header = goal->object_pose.header;

        auto feedback = std::make_shared<ComputeGraspPosesAction::Feedback>();
        for (const double tilt : tilt_angles_) {
            if (goal_handle->is_canceling()) {
                result->message = "Canceled";
                goal_handle->canceled(result);
                return;
            }
            feedback->tilt = tilt;
            goal_handle->publish_feedback(feedback);

            const auto candidate = make_candidate(tilt, yaw, object_centre, grasp_height);
            const auto pre_grasp = to_tip_pose(candidate.pre_grasp, *tip_to_tool, header);
            const auto grasp = to_tip_pose(candidate.grasp, *tip_to_tool, header);
            const auto lift = to_tip_pose(candidate.lift, *tip_to_tool, header);
            if (!has_ik(grasp) || !has_ik(pre_grasp) || !has_ik(lift)) {
                RCLCPP_DEBUG(get_logger(), "Tilt %.2f rad: no collision-free IK", tilt);
                continue;
            }

            result->success = true;
            result->tilt = tilt;
            result->pre_grasp_pose = pre_grasp;
            result->grasp_pose = grasp;
            result->lift_pose = lift;
            result->message = "Reachable grasp found";
            const auto & p = grasp.pose.position;
            RCLCPP_INFO(
                get_logger(), "Grasp: %s at (%.3f, %.3f, %.3f) in '%s', tilt %.2f rad", tip_frame_.c_str(), p.x, p.y,
                p.z, header.frame_id.c_str(), tilt);
            goal_handle->succeed(result);
            return;
        }
        fail("No tilt in tilt_angles gives a collision-free grasp");
    }

    ComputeGraspPoses::GraspCandidate ComputeGraspPoses::make_candidate(
        double tilt, double yaw, const tf2::Vector3 & centre, double grasp_height) const
    {
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, M_PI - tilt, yaw);
        const tf2::Matrix3x3 rotation(orientation);
        const tf2::Vector3 tool_axis = rotation.getColumn(2);
        const tf2::Vector3 grasp_point(centre.x(), centre.y(), grasp_height);

        GraspCandidate candidate;
        candidate.tilt = tilt;
        candidate.grasp = tf2::Transform(orientation, grasp_point);
        candidate.pre_grasp = tf2::Transform(orientation, grasp_point - approach_distance_ * tool_axis);
        candidate.lift = tf2::Transform(orientation, grasp_point + tf2::Vector3(0.0, 0.0, lift_distance_));
        return candidate;
    }

    geometry_msgs::msg::PoseStamped ComputeGraspPoses::to_tip_pose(
        const tf2::Transform & tool, const tf2::Transform & tip_to_tool, const std_msgs::msg::Header & header) const
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = header;
        tf2::toMsg(tool * tip_to_tool.inverse(), pose.pose);
        return pose;
    }

    bool ComputeGraspPoses::has_ik(const geometry_msgs::msg::PoseStamped & tip_pose)
    {
        auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
        auto & ik = request->ik_request;
        ik.group_name = planning_group_;
        ik.ik_link_name = tip_frame_;
        ik.pose_stamped = tip_pose;
        ik.robot_state.is_diff = true;
        ik.avoid_collisions = true;
        ik.timeout = rclcpp::Duration::from_seconds(ik_timeout_);

        auto future = ik_client_->async_send_request(request);
        const auto wait = std::chrono::duration<double>(ik_timeout_) + kIkCallMargin;
        if (future.wait_for(wait) != std::future_status::ready) {
            ik_client_->remove_pending_request(future);
            RCLCPP_WARN(get_logger(), "IK request timed out");
            return false;
        }
        return future.get()->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
    }

    std::optional<tf2::Transform> ComputeGraspPoses::lookup_tip_to_tool()
    {
        try {
            tf2::Transform tip_to_tool;
            tf2::fromMsg(
                tf_buffer_->lookupTransform(tip_frame_, tool_frame_, tf2::TimePointZero).transform, tip_to_tool);
            return tip_to_tool;
        } catch (const tf2::TransformException & e) {
            RCLCPP_WARN(get_logger(), "%s", e.what());
            return std::nullopt;
        }
    }

} // namespace bcn_manipulation

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_manipulation::ComputeGraspPoses)
