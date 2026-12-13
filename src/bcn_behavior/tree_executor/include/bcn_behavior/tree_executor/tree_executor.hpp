#pragma once

#include <memory>
#include <optional>
#include <string>

#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <behaviortree_ros2/tree_execution_server.hpp>
#include <rclcpp/rclcpp.hpp>

namespace bcn_behavior
{
    namespace bcn_executor
    {
        /// @brief Runs the behavior trees requested on the `ExecuteTree` action.
        class TreeExecutor : public BT::TreeExecutionServer
        {
            public:
                explicit TreeExecutor(const rclcpp::NodeOptions & options)
                : BT::TreeExecutionServer(std::make_shared<rclcpp::Node>("tree_executor", options))
                {
                }

                void onTreeCreated(BT::Tree & tree) override;

                std::optional<std::string>
                onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled) override;

            private:
                std::shared_ptr<BT::StdCoutLogger> logger_cout_;   ///< Prints node transitions of the running tree.
        };
    } // namespace bcn_executor
} // namespace bcn_behavior
