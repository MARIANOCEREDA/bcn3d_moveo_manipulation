#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include "bcn_perception_interfaces/action/detect_object.hpp"

namespace bcn_behavior
{
    /**
     * @brief BT leaf `DetectObject`: sends a goal to bcn_perception's DetectObject server and returns
     * RUNNING until the detection finishes. Halting the tree cancels the goal.
     * @details Output ports: `object_pose` (centre of the first detection's 3D box) and `object_size`
     * (its size [m]). `action_name` defaults to `detect_object`. FAILURE when nothing is detected.
     */
    class DetectObjectAction : public BT::RosActionNode<bcn_perception_interfaces::action::DetectObject>
    {
        public:
            DetectObjectAction(
                const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

            static BT::PortsList providedPorts();

            bool setGoal(Goal & goal) override;
            BT::NodeStatus onResultReceived(const WrappedResult & result) override;
            BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
    };
} // namespace bcn_behavior
