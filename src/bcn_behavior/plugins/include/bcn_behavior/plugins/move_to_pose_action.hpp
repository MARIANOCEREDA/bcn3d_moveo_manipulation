#pragma once

#include <memory>
#include <string>

#include <behaviortree_ros2/bt_action_node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "bcn_manipulation_msgs/action/move_to_pose.hpp"

namespace bcn_behavior
{
    /**
     * @brief BT leaf `MoveToPose`: sends a goal to bcn_manipulation's MoveToPose server and returns
     * RUNNING until the motion finishes. Halting the tree cancels the goal.
     * @details Ports: `group`, `pose` (target pose of the group's tip link), `speed_scale` and
     * `acceleration_scale` (default 0.5), plus `action_name`, which defaults to `move_to_pose`.
     */
    class MoveToPoseAction : public BT::RosActionNode<bcn_manipulation_msgs::action::MoveToPose>
    {
        public:
            MoveToPoseAction(
                const std::string & name, const BT::NodeConfig & conf, const BT::RosNodeParams & params);

            static BT::PortsList providedPorts();

            bool setGoal(Goal & goal) override;
            BT::NodeStatus onResultReceived(const WrappedResult & result) override;
            BT::NodeStatus onFeedback(const std::shared_ptr<const Feedback> feedback) override;
            BT::NodeStatus onFailure(BT::ActionNodeErrorCode error) override;
    };
} // namespace bcn_behavior

namespace BT
{
    /**
     * @brief Parses `frame_id;x;y;z;qx;qy;qz;qw`, or the same without `frame_id` (empty = planning frame).
     * @throws BT::RuntimeError on a wrong field count or a non-numeric field.
     */
    template<>
    inline geometry_msgs::msg::PoseStamped convertFromString(StringView str)
    {
        auto parts = splitString(str, ';');
        if (parts.size() != 7 && parts.size() != 8) {
            throw RuntimeError("PoseStamped: expected [frame_id;]x;y;z;qx;qy;qz;qw, got: ", str);
        }
        geometry_msgs::msg::PoseStamped pose;
        if (parts.size() == 8) {
            pose.header.frame_id = std::string(parts.front());
            parts.erase(parts.begin());
        }
        pose.pose.position.x = convertFromString<double>(parts[0]);
        pose.pose.position.y = convertFromString<double>(parts[1]);
        pose.pose.position.z = convertFromString<double>(parts[2]);
        pose.pose.orientation.x = convertFromString<double>(parts[3]);
        pose.pose.orientation.y = convertFromString<double>(parts[4]);
        pose.pose.orientation.z = convertFromString<double>(parts[5]);
        pose.pose.orientation.w = convertFromString<double>(parts[6]);
        return pose;
    }
} // namespace BT
