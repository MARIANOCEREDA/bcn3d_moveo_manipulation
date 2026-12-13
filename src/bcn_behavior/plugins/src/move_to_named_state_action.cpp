#include "bcn_behavior/plugins/move_to_named_state_action.hpp"

#include <behaviortree_ros2/plugins.hpp>

namespace bcn_behavior
{
    namespace
    {
        constexpr double kDefaultScale = 0.5;
    } // namespace

    MoveToNamedStateAction::MoveToNamedStateAction(
        const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
    : BT::RosActionNode<bcn_manipulation_msgs::action::MoveToNamedState>(name, conf, params)
    {
    }

    BT::PortsList MoveToNamedStateAction::providedPorts()
    {
        return providedBasicPorts({
            BT::InputPort<std::string>("group", "MoveIt planning group"),
            BT::InputPort<std::string>("state", "SRDF named state of the group"),
            BT::InputPort<double>("speed_scale", kDefaultScale, "Max velocity scaling factor, (0, 1]"),
            BT::InputPort<double>("acceleration_scale", kDefaultScale, "Max acceleration scaling factor, (0, 1]"),
        });
    }

    bool MoveToNamedStateAction::setGoal(Goal & goal)
    {
        const auto group = getInput<std::string>("group");
        const auto state = getInput<std::string>("state");
        const auto speed_scale = getInput<double>("speed_scale");
        const auto acceleration_scale = getInput<double>("acceleration_scale");
        if (!group || !state || !speed_scale || !acceleration_scale) {
            const std::string error = !group ? group.error()
                                    : !state ? state.error()
                                    : !speed_scale ? speed_scale.error()
                                                   : acceleration_scale.error();
            RCLCPP_ERROR(logger(), "%s: bad port: %s", name().c_str(), error.c_str());
            return false;
        }
        goal.group = group.value();
        goal.state = state.value();
        goal.speed_scale = static_cast<float>(speed_scale.value());
        goal.acceleration_scale = static_cast<float>(acceleration_scale.value());
        RCLCPP_INFO(logger(), "%s: %s -> %s", name().c_str(), goal.group.c_str(), goal.state.c_str());
        return true;
    }

    BT::NodeStatus MoveToNamedStateAction::onResultReceived(const WrappedResult & result)
    {
        if (!result.result->success) {
            RCLCPP_ERROR(logger(), "%s: failed: %s", name().c_str(), result.result->message.c_str());
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus MoveToNamedStateAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
    {
        RCLCPP_DEBUG(logger(), "%s: %s", name().c_str(), feedback->phase.c_str());
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus MoveToNamedStateAction::onFailure(BT::ActionNodeErrorCode error)
    {
        RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }
} // namespace bcn_behavior

// Not CreateRosNodePlugin: it would leave action_name without a default, so every tree would have to set it.
BT_REGISTER_ROS_NODES(factory, params)
{
    BT::RosNodeParams node_params = params;
    node_params.default_port_value = "move_to_named_state";
    factory.registerNodeType<bcn_behavior::MoveToNamedStateAction>("MoveToNamedState", node_params);
}
