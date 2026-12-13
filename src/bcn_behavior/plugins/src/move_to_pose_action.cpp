#include "bcn_behavior/plugins/move_to_pose_action.hpp"

#include <behaviortree_ros2/plugins.hpp>

namespace bcn_behavior
{
    namespace
    {
        constexpr double kDefaultScale = 0.5;
    } // namespace

    MoveToPoseAction::MoveToPoseAction(
        const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
    : BT::RosActionNode<bcn_manipulation_msgs::action::MoveToPose>(name, conf, params)
    {
    }

    BT::PortsList MoveToPoseAction::providedPorts()
    {
        return providedBasicPorts({
            BT::InputPort<std::string>("group", "MoveIt planning group"),
            BT::InputPort<geometry_msgs::msg::PoseStamped>("pose", "Target pose of the group's tip link"),
            BT::InputPort<double>("speed_scale", kDefaultScale, "Max velocity scaling factor, (0, 1]"),
            BT::InputPort<double>("acceleration_scale", kDefaultScale, "Max acceleration scaling factor, (0, 1]"),
        });
    }

    bool MoveToPoseAction::setGoal(Goal & goal)
    {
        const auto group = getInput<std::string>("group");
        const auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
        const auto speed_scale = getInput<double>("speed_scale");
        const auto acceleration_scale = getInput<double>("acceleration_scale");
        if (!group || !pose || !speed_scale || !acceleration_scale) {
            const std::string error = !group ? group.error()
                                    : !pose ? pose.error()
                                    : !speed_scale ? speed_scale.error()
                                                   : acceleration_scale.error();
            RCLCPP_ERROR(logger(), "%s: bad port: %s", name().c_str(), error.c_str());
            return false;
        }
        goal.group = group.value();
        goal.pose = pose.value();
        goal.speed_scale = static_cast<float>(speed_scale.value());
        goal.acceleration_scale = static_cast<float>(acceleration_scale.value());

        const auto & p = goal.pose.pose.position;
        RCLCPP_INFO(
            logger(), "%s: %s -> (%.3f, %.3f, %.3f) in '%s'", name().c_str(), goal.group.c_str(), p.x, p.y, p.z,
            goal.pose.header.frame_id.c_str());
        return true;
    }

    BT::NodeStatus MoveToPoseAction::onResultReceived(const WrappedResult & result)
    {
        if (!result.result->success) {
            RCLCPP_ERROR(
                logger(), "%s: failed (%s): %s", name().c_str(), result.result->error_code.c_str(),
                result.result->message.c_str());
            return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus MoveToPoseAction::onFeedback(const std::shared_ptr<const Feedback> feedback)
    {
        RCLCPP_DEBUG(logger(), "%s: %s", name().c_str(), feedback->phase.c_str());
        return BT::NodeStatus::RUNNING;
    }

    BT::NodeStatus MoveToPoseAction::onFailure(BT::ActionNodeErrorCode error)
    {
        RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }
} // namespace bcn_behavior

// Not CreateRosNodePlugin: it would leave action_name without a default, so every tree would have to set it.
BT_REGISTER_ROS_NODES(factory, params)
{
    BT::RosNodeParams node_params = params;
    node_params.default_port_value = "move_to_pose";
    factory.registerNodeType<bcn_behavior::MoveToPoseAction>("MoveToPose", node_params);
}
