#include "bcn_behavior/plugins/compute_grasp_poses_action.hpp"

#include <behaviortree_ros2/plugins.hpp>

namespace bcn_behavior
{

    ComputeGraspPosesAction::ComputeGraspPosesAction(
        const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
    : BT::RosActionNode<bcn_manipulation_msgs::action::ComputeGraspPoses>(name, conf, params)
    {
    }

    BT::PortsList ComputeGraspPosesAction::providedPorts()
    {
        return providedBasicPorts({
            BT::InputPort<geometry_msgs::msg::PoseStamped>("object_pose", "Object centre in the planning frame"),
            BT::InputPort<geometry_msgs::msg::Vector3>("object_size", "Object box size [m]"),
            BT::OutputPort<geometry_msgs::msg::PoseStamped>("pre_grasp_pose", "Approach pose above the object"),
            BT::OutputPort<geometry_msgs::msg::PoseStamped>(
                "grasp_pose", "Pose with the object between the fingers"),
            BT::OutputPort<geometry_msgs::msg::PoseStamped>("lift_pose", "Pose after lifting the object"),
        });
    }

    bool ComputeGraspPosesAction::setGoal(Goal & goal)
    {
        const auto object_pose = getInput<geometry_msgs::msg::PoseStamped>("object_pose");
        const auto object_size = getInput<geometry_msgs::msg::Vector3>("object_size");
        if (!object_pose || !object_size) {
            const std::string error = !object_pose ? object_pose.error() : object_size.error();
            RCLCPP_ERROR(logger(), "%s: bad port: %s", name().c_str(), error.c_str());
            return false;
        }
        goal.object_pose = object_pose.value();
        goal.object_size = object_size.value();
        return true;
    }

    BT::NodeStatus ComputeGraspPosesAction::onResultReceived(const WrappedResult & result)
    {
        if (!result.result->success) {
            RCLCPP_ERROR(logger(), "%s: failed: %s", name().c_str(), result.result->message.c_str());
            return BT::NodeStatus::FAILURE;
        }
        setOutput("pre_grasp_pose", result.result->pre_grasp_pose);
        setOutput("grasp_pose", result.result->grasp_pose);
        setOutput("lift_pose", result.result->lift_pose);
        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus ComputeGraspPosesAction::onFailure(BT::ActionNodeErrorCode error)
    {
        RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }
} // namespace bcn_behavior

// Not CreateRosNodePlugin: it would leave action_name without a default, so every tree would have to set it.
BT_REGISTER_ROS_NODES(factory, params)
{
    BT::RosNodeParams node_params = params;
    node_params.default_port_value = "compute_grasp_poses";
    factory.registerNodeType<bcn_behavior::ComputeGraspPosesAction>("ComputeGraspPoses", node_params);
}
