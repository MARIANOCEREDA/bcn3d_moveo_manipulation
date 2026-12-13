#include "bcn_manipulation/move_to_named_state_action_server.hpp"

#include <chrono>
#include <thread>

#include <rclcpp_components/register_node_macro.hpp>

namespace bcn_manipulation
{
    MoveToNamedState::MoveToNamedState(const rclcpp::NodeOptions & options)
    : rclcpp::Node("move_to_named_state", options)
    {
        action_name_ = declare_parameter<std::string>("action_name", "move_to_named_state");
        const auto groups = declare_parameter<std::vector<std::string>>(
            "planning_groups", {kArmMoveGroup, kGripperMoveGroup});
        const auto server_timeout = declare_parameter<double>("server_timeout", 10.0);
        arm_ = std::make_unique<MoveArmInterface>(groups, server_timeout);

        action_server_ = rclcpp_action::create_server<bcn_manipulation_msgs::action::MoveToNamedState>(
            this, action_name_,
            std::bind(&MoveToNamedState::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&MoveToNamedState::handle_cancel, this, std::placeholders::_1),
            std::bind(&MoveToNamedState::handle_accepted, this, std::placeholders::_1));

        init_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        init_timer_ = create_wall_timer(
            std::chrono::seconds(1),
            [this]() {
                if (arm_->init(shared_from_this())) {
                    init_timer_->cancel();
                    RCLCPP_INFO(
                        get_logger(), "Ready: %zu planning groups, serving %s", arm_->group_count(),
                        action_name_.c_str());
                }
            },
            init_group_);
    }

    rclcpp_action::GoalResponse MoveToNamedState::handle_goal(
        [[maybe_unused]] const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const bcn_manipulation_msgs::action::MoveToNamedState::Goal> goal)
    {
        if (!arm_->ready()) {
            RCLCPP_WARN(get_logger(), "Rejecting goal: MoveIt is not ready yet");
            return rclcpp_action::GoalResponse::REJECT;
        }
        if (!arm_->has_group(goal->group)) {
            RCLCPP_WARN(get_logger(), "Rejecting goal: unknown planning group '%s'", goal->group.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse MoveToNamedState::handle_cancel(const MoveToNamedStateGoalHandle goal_handle)
    {
        RCLCPP_INFO(get_logger(), "Received request to cancel goal");
        arm_->stop(goal_handle->get_goal()->group);
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void MoveToNamedState::handle_accepted(const MoveToNamedStateGoalHandle goal_handle)
    {
        std::thread{std::bind(&MoveToNamedState::moveToNamedState, this, std::placeholders::_1), goal_handle}
            .detach();
    }

    void MoveToNamedState::moveToNamedState(const MoveToNamedStateGoalHandle goal_handle)
    {
        const auto goal = goal_handle->get_goal();
        RCLCPP_INFO(get_logger(), "Moving group '%s' to '%s'", goal->group.c_str(), goal->state.c_str());

        const auto motion = arm_->move(
            goal->group,
            [&goal](MoveArmInterface::MoveGroup & move_group) { return move_group.setNamedTarget(goal->state); },
            {goal->speed_scale, goal->acceleration_scale},
            [&goal_handle](MotionPhase phase) {
                auto feedback = std::make_shared<bcn_manipulation_msgs::action::MoveToNamedState::Feedback>();
                feedback->phase = to_string(phase);
                goal_handle->publish_feedback(feedback);
            });

        auto result = std::make_shared<bcn_manipulation_msgs::action::MoveToNamedState::Result>();
        result->success = motion.success;
        result->message = motion.success ? "Reached '" + goal->state + "'" : motion.message;
        if (motion.success) {
            goal_handle->succeed(result);
        } else if (goal_handle->is_canceling()) {
            goal_handle->canceled(result);
        } else {
            goal_handle->abort(result);
        }
    }

} // namespace bcn_manipulation

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_manipulation::MoveToNamedState)
