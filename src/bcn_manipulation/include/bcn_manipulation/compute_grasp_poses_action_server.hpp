#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "bcn_manipulation_msgs/action/compute_grasp_poses.hpp"

namespace bcn_manipulation
{
    using ComputeGraspPosesAction = bcn_manipulation_msgs::action::ComputeGraspPoses;
    using ComputeGraspPosesGoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<ComputeGraspPosesAction>>;

    /**
     * @brief Serves `ComputeGraspPoses`: pre-grasp, grasp and lift poses of the arm's tip link for an object box,
     * with the first tilt in `tilt_angles` that `move_group` can reach without collisions.
     * @details The tool axis points down, tilted by the candidate angle in the vertical plane through the
     * object and the frame's z axis (`atan2(y, x)`); a 5-DOF arm can't leave that plane. The z axis must be
     * joint_1's, as in `world`/`base_link`. Each candidate's three poses are checked with `ik_service`
     * (`moveit_msgs/GetPositionIK`, collisions on). Poses are computed for `tool_frame` and returned for
     * `tip_frame`, the link `MoveToPose` moves, with the fixed `tip_frame`→`tool_frame` transform from TF.
     * Needs a multi-threaded executor: a goal waits for IK responses on its own thread.
     * @par Usage
     * `ros2 run bcn_manipulation bcn_compute_grasp_poses_node --ros-args -p grasp_depth:=0.03`
     */
    class ComputeGraspPoses : public rclcpp::Node
    {
        public:
            explicit ComputeGraspPoses(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

        private:
            /// @brief Tool frame poses of one candidate, in the object's frame.
            struct GraspCandidate
            {
                double tilt{};  ///< [rad]
                tf2::Transform pre_grasp;
                tf2::Transform grasp;
                tf2::Transform lift;
            };

            void handle_accepted(const ComputeGraspPosesGoalHandle goal_handle);

            /// @brief Runs on its own thread: tries the tilts in order and sets the goal's result.
            void execute(const ComputeGraspPosesGoalHandle goal_handle);

            /// @brief Tool frame poses for `tilt`; `centre` and `grasp_height` in the object's frame [m].
            GraspCandidate make_candidate(double tilt, double yaw, const tf2::Vector3 & centre, double grasp_height) const;

            /// @brief Tool frame pose to a tip frame pose.
            geometry_msgs::msg::PoseStamped to_tip_pose(
                const tf2::Transform & tool, const tf2::Transform & tip_to_tool, const std_msgs::msg::Header & header) const;

            /**
             * @brief Asks `ik_service` for a collision-free solution of the planning group.
             * @return False if there is none or the service doesn't answer within `ik_timeout`.
             */
            bool has_ik(const geometry_msgs::msg::PoseStamped & tip_pose);

            /// @brief `tool_frame` in `tip_frame`; empty if TF doesn't have it yet.
            std::optional<tf2::Transform> lookup_tip_to_tool();

            std::string action_name_;
            std::string tip_frame_;
            std::string tool_frame_;
            std::string planning_group_;
            double grasp_depth_{};        ///< tool frame below the object's top [m]
            double min_grasp_height_{};   ///< lowest tool frame z in the object's frame [m]
            double approach_distance_{};  ///< pre-grasp backed off along the tool axis [m]
            double lift_distance_{};      ///< lift above the grasp [m]
            double ik_timeout_{};         ///< per IK request, solver time; the call waits a bit longer [s]
            std::vector<double> tilt_angles_;  ///< candidates in order of preference [rad]

            std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
            rclcpp::CallbackGroup::SharedPtr ik_group_;
            rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
            rclcpp_action::Server<ComputeGraspPosesAction>::SharedPtr action_server_;
    };

} // namespace bcn_manipulation
