#pragma once

#include <memory>
#include <string>

#include "bcn_manipulation/move_arm_interface.hpp"
#include "bcn_manipulation_msgs/action/move_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace bcn_manipulation
{
    using ServerGoalHandleMoveToPose =
        rclcpp_action::ServerGoalHandle<bcn_manipulation_msgs::action::MoveToPose>;
    using MoveToPoseGoalHandle = std::shared_ptr<ServerGoalHandleMoveToPose>;

    /**
     * @brief Serves the `MoveToPose` action: moves a planning group to a target pose of its tip link.
     */
    class MoveToPose : public rclcpp::Node
    {
        public:
            explicit MoveToPose(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

        private:
            rclcpp_action::GoalResponse handle_goal(
                [[maybe_unused]] const rclcpp_action::GoalUUID & uuid,
                std::shared_ptr<const bcn_manipulation_msgs::action::MoveToPose::Goal> goal);
            rclcpp_action::CancelResponse handle_cancel(const MoveToPoseGoalHandle goal_handle);
            void handle_accepted(const MoveToPoseGoalHandle goal_handle);

            /// @brief Runs the motion and sets the goal's result.
            void moveToPose(const MoveToPoseGoalHandle goal_handle);

            std::string action_name_;
            std::unique_ptr<MoveArmInterface> arm_;

            rclcpp::CallbackGroup::SharedPtr init_group_;
            rclcpp::TimerBase::SharedPtr init_timer_;
            rclcpp_action::Server<bcn_manipulation_msgs::action::MoveToPose>::SharedPtr action_server_;
    };

} // namespace bcn_manipulation
