#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/bt_action_node.hpp>

#include "bcn_manipulation_msgs/action/move_to_named_state.hpp"

namespace bcn_behavior
{
    /**
     * @brief BT leaf `MoveToNamedState`: sends a goal to bcn_manipulation's MoveToNamedState server and returns
     * RUNNING until the motion finishes. Halting the tree cancels the goal.
     * @details Ports: `group`, `state` (an SRDF named state of that group), `speed_scale` and
     * `acceleration_scale` (default 0.5), plus `action_name`, which defaults to `move_to_named_state`.
     */
    class MoveToNamedStateAction : public BT::RosActionNode<bcn_manipulation_msgs::action::MoveToNamedState>
    {
        public:
            MoveToNamedStateAction(
                const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

            static BT::PortsList providedPorts();

            bool setGoal(Goal & goal) override;
            BT::NodeStatus onResultReceived(const WrappedResult & result) override;
            BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
            BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
    };
} // namespace bcn_behavior
