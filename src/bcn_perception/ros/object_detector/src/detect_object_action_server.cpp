#include "bcn_perception/object_detector/detect_object_action_server.hpp"

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"

namespace bcn_perception
{

    DetectObjectActionServer::DetectObjectActionServer(const rclcpp::NodeOptions & options)
    : rclcpp::Node(
          "detect_object_action_server", rclcpp::NodeOptions(options).use_intra_process_comms(true))
    {
        declare_parameter<std::string>("action_name", "detect_object");
        declare_parameter<std::string>("detections_topic", "/objects/detections");

        get_parameter("action_name", action_name_);
        get_parameter("detections_topic", detections_topic_);

        cb_group_action_server_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        cb_group_detections_sub_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        rclcpp::SubscriptionOptions sub_options;
        sub_options.callback_group = cb_group_detections_sub_;

        detections_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
            detections_topic_, 5,
            [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr msg) {
                detections_callback(std::move(msg));
            },
            sub_options);

        action_server_ = rclcpp_action::create_server<bcn_perception_interfaces::action::DetectObject>(
            this, action_name_,
            std::bind(
                &DetectObjectActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&DetectObjectActionServer::handle_cancel, this, std::placeholders::_1),
            std::bind(&DetectObjectActionServer::handle_accepted, this, std::placeholders::_1),
            rcl_action_server_get_default_options(), cb_group_action_server_);

        RCLCPP_INFO(
            get_logger(), "Serving '%s' with the last detections on %s", action_name_.c_str(),
            detections_topic_.c_str());
    }

    rclcpp_action::GoalResponse DetectObjectActionServer::handle_goal(
        [[maybe_unused]] const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const bcn_perception_interfaces::action::DetectObject::Goal> goal)
    {
        (void)goal;
        RCLCPP_INFO(get_logger(), "Received goal request");
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse
    DetectObjectActionServer::handle_cancel(const DetectObjectGoalHandle goal_handle)
    {
        (void)goal_handle;
        RCLCPP_INFO(get_logger(), "Received request to cancel goal");
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void DetectObjectActionServer::handle_accepted(const DetectObjectGoalHandle goal_handle)
    {
        (void)goal_handle;
        RCLCPP_INFO(get_logger(), "Goal accepted");
        std::thread(std::bind(&DetectObjectActionServer::execute, this, goal_handle)).detach();
    }

    void
    DetectObjectActionServer::detections_callback(vision_msgs::msg::Detection3DArray::ConstSharedPtr msg)
    {
        {
            std::unique_lock<std::mutex> lock(detections_mutex_);
            last_detections_ = std::move(msg);
            new_detections_available_ = true;
        }
        detections_cv_.notify_one();
    }

    void DetectObjectActionServer::execute(const DetectObjectGoalHandle goal_handle)
    {
        auto result = std::make_shared<bcn_perception_interfaces::action::DetectObject::Result>();
        vision_msgs::msg::Detection3DArray::ConstSharedPtr detections;
        {
            std::unique_lock<std::mutex> lock(detections_mutex_);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            const bool got = detections_cv_.wait_until(lock, deadline, [&] {
                return new_detections_available_ || goal_handle->is_canceling() || !rclcpp::ok();
            });
            if (got && new_detections_available_) {
                detections = last_detections_;
                new_detections_available_ = false;
            }
        }

        if (goal_handle->is_canceling()) {
            result->success = false;
            goal_handle->canceled(result);
            RCLCPP_INFO(get_logger(), "Goal canceled");
            return;
        }

        if (!detections) {
            result->success = false;
            goal_handle->abort(result);
            RCLCPP_WARN(get_logger(), "No detections received within 5 seconds, aborting goal");
            return;
        }

        result->success = true;
        result->detections = *detections;
        goal_handle->succeed(result);
        RCLCPP_INFO(get_logger(), "Goal succeeded");
    }

} // namespace bcn_perception

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_perception::DetectObjectActionServer)
