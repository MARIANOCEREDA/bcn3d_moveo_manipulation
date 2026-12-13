#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include "bcn_manipulation_msgs/action/compute_grasp_poses.hpp"

namespace bcn_behavior
{
    /**
     * @brief BT leaf `ComputeGraspPoses`: sends an object box to bcn_manipulation's ComputeGraspPoses
     * server and returns RUNNING until the poses arrive.
     * @details Inputs `object_pose` and `object_size` (as `DetectObject` writes them). Outputs
     * `pre_grasp_pose`, `grasp_pose` and `lift_pose`, poses of the arm's tip link for `MoveToPose`.
     * `action_name` defaults to `compute_grasp_poses`.
     */
    class ComputeGraspPosesAction : public BT::RosActionNode<bcn_manipulation_msgs::action::ComputeGraspPoses>
    {
        public:
            ComputeGraspPosesAction(
                const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

            static BT::PortsList providedPorts();

            bool setGoal(Goal & goal) override;
            BT::NodeStatus onResultReceived(const WrappedResult & result) override;
            BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
    };
} // namespace bcn_behavior
