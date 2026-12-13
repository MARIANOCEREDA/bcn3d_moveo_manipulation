#pragma once

#include <memory>
#include <string>

#include "bcn_manipulation/move_arm_interface.hpp"
#include "bcn_manipulation_msgs/action/move_to_named_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace bcn_manipulation
{
    using ServerGoalHandleMoveToNamedState =
        rclcpp_action::ServerGoalHandle<bcn_manipulation_msgs::action::MoveToNamedState>;
    using MoveToNamedStateGoalHandle = std::shared_ptr<ServerGoalHandleMoveToNamedState>;

    /**
     * @brief Serves the `MoveToNamedState` action: moves a planning group to one of its SRDF named states.
     */
    class MoveToNamedState : public rclcpp::Node
    {
        public:
            explicit MoveToNamedState(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

        private:
            rclcpp_action::GoalResponse handle_goal(
                [[maybe_unused]] const rclcpp_action::GoalUUID & uuid,
                std::shared_ptr<const bcn_manipulation_msgs::action::MoveToNamedState::Goal> goal);
            rclcpp_action::CancelResponse handle_cancel(const MoveToNamedStateGoalHandle goal_handle);
            void handle_accepted(const MoveToNamedStateGoalHandle goal_handle);

            /// @brief Runs the motion and sets the goal's result.
            void moveToNamedState(const MoveToNamedStateGoalHandle goal_handle);

            std::string action_name_;
            std::unique_ptr<MoveArmInterface> arm_;

            rclcpp::CallbackGroup::SharedPtr init_group_;
            rclcpp::TimerBase::SharedPtr init_timer_;
            rclcpp_action::Server<bcn_manipulation_msgs::action::MoveToNamedState>::SharedPtr action_server_;
    };

} // namespace bcn_manipulation
