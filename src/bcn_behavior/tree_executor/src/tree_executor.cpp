#include "bcn_behavior/tree_executor/tree_executor.hpp"

#include <rclcpp_components/register_node_macro.hpp>

namespace bcn_behavior
{
    namespace bcn_executor
    {
        void TreeExecutor::onTreeCreated(BT::Tree & tree)
        {
            logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
        }

        std::optional<std::string>
        TreeExecutor::onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled)
        {
            logger_cout_->flush();
            logger_cout_.reset();

            const rclcpp::Logger logger = node()->get_logger();
            if (was_cancelled) {
                RCLCPP_INFO(logger, "Tree '%s' was cancelled.", treeName().c_str());
                return std::nullopt;
            }

            if (status == BT::NodeStatus::FAILURE) {
                RCLCPP_ERROR(logger, "Tree '%s' failed.", treeName().c_str());
                return "Tree execution failed.";
            }

            RCLCPP_INFO(logger, "Tree '%s' finished: %s", treeName().c_str(), BT::toStr(status).c_str());
            return std::nullopt;
        }
    } // namespace bcn_executor
} // namespace bcn_behavior

RCLCPP_COMPONENTS_REGISTER_NODE(bcn_behavior::bcn_executor::TreeExecutor)
