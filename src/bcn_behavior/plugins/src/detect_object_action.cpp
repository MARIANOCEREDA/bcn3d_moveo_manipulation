#include "bcn_behavior/plugins/detect_object_action.hpp"

#include <behaviortree_ros2/plugins.hpp>

namespace bcn_behavior
{

    DetectObjectAction::DetectObjectAction(
        const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params)
    : BT::RosActionNode<bcn_perception_interfaces::action::DetectObject>(name, conf, params)
    {
    }

    BT::PortsList DetectObjectAction::providedPorts()
    {
        return providedBasicPorts({
            BT::OutputPort<geometry_msgs::msg::PoseStamped>(
                "object_pose", "Centre of the first detected object, in the detections' frame"),
            BT::OutputPort<geometry_msgs::msg::Vector3>("object_size", "Object box size [m]"),
        });
    }

    bool DetectObjectAction::setGoal(Goal & goal)
    {
        goal.trigger = true;
        return true;
    }

    BT::NodeStatus DetectObjectAction::onResultReceived(const WrappedResult & result)
    {
        if (!result.result->success) {
            RCLCPP_ERROR(logger(), "%s: failed: %s", name().c_str(), result.result->message.c_str());
            return BT::NodeStatus::FAILURE;
        }

        const auto & detections = result.result->detections;
        if (detections.detections.empty()) {
            RCLCPP_ERROR(logger(), "%s: no object detected", name().c_str());
            return BT::NodeStatus::FAILURE;
        }

        const auto & bbox = detections.detections.front().bbox;
        geometry_msgs::msg::PoseStamped object_pose;
        object_pose.header = detections.header;
        object_pose.pose = bbox.center;
        setOutput("object_pose", object_pose);
        setOutput("object_size", bbox.size);

        RCLCPP_INFO(logger(), "%s: detected object at %f %f %f", name().c_str(),
            object_pose.pose.position.x, object_pose.pose.position.y, object_pose.pose.position.z);

        return BT::NodeStatus::SUCCESS;
    }

    BT::NodeStatus DetectObjectAction::onFailure(BT::ActionNodeErrorCode error)
    {
        RCLCPP_ERROR(logger(), "%s: %s", name().c_str(), BT::toStr(error));
        return BT::NodeStatus::FAILURE;
    }
} // namespace bcn_behavior

// Not CreateRosNodePlugin: it would leave action_name without a default, so every tree would have to set it.
BT_REGISTER_ROS_NODES(factory, params)
{
    BT::RosNodeParams node_params = params;
    node_params.default_port_value = "detect_object";
    factory.registerNodeType<bcn_behavior::DetectObjectAction>("DetectObject", node_params);
}
