#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "bcn_perception_interfaces/action/detect_object.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

namespace bcn_perception
{
    using ServerGoalHandleDetectObject =
        rclcpp_action::ServerGoalHandle<bcn_perception_interfaces::action::DetectObject>;
    using DetectObjectGoalHandle = std::shared_ptr<ServerGoalHandleDetectObject>;

    /**
     * @brief Serves DetectObject with the last detections published by object_detector_node.
     * @details Does no image processing: it only caches the latest message on detections_topic.
     */
    class DetectObjectActionServer : public rclcpp::Node
    {
        public:
            explicit DetectObjectActionServer(const rclcpp::NodeOptions & options);

        private:
            rclcpp_action::GoalResponse handle_goal(
                [[maybe_unused]] const rclcpp_action::GoalUUID & uuid,
                std::shared_ptr<const bcn_perception_interfaces::action::DetectObject::Goal> goal);
            rclcpp_action::CancelResponse handle_cancel(const DetectObjectGoalHandle goal_handle);
            void handle_accepted(const DetectObjectGoalHandle goal_handle);

            void detections_callback(vision_msgs::msg::Detection3DArray::ConstSharedPtr msg);

            /**
             * @brief Latest detections received.
             * @return nullptr if none has arrived yet.
             */
            void execute(const DetectObjectGoalHandle goal_handle);

            std::string detections_topic_;
            std::string action_name_;

            rclcpp_action::Server<bcn_perception_interfaces::action::DetectObject>::SharedPtr action_server_;
            rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detections_sub_;
            vision_msgs::msg::Detection3DArray::ConstSharedPtr last_detections_;

            rclcpp::CallbackGroup::SharedPtr cb_group_action_server_;
            rclcpp::CallbackGroup::SharedPtr cb_group_detections_sub_;

            mutable std::mutex detections_mutex_;
            std::condition_variable detections_cv_;
            std::atomic<bool> new_detections_available_{false};
    };
} // namespace bcn_perception
