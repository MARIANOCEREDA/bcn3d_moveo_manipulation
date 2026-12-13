#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_model/robot_model.hpp>

#include "rclcpp/rclcpp.hpp"

namespace bcn_manipulation
{
    inline const std::string kArmMoveGroup = "arm";
    inline const std::string kGripperMoveGroup = "gripper";

    /// @brief Phases of a motion, in the order they run.
    enum class MotionPhase
    {
        kSettingUp,
        kPlanning,
        kExecuting
    };

    /// @brief Feedback string of @p phase.
    const char * to_string(MotionPhase phase);

    /// @brief Outcome of a motion or of one of its phases.
    struct MotionResult
    {
        bool success{false};
        MotionPhase phase{MotionPhase::kSettingUp}; ///< last phase run
        std::string error_code;                     ///< MoveIt error code name, empty if none
        std::string message;

        explicit operator bool() const { return success; }
    };

    /// @brief Speed and acceleration scaling factors, (0, 1].
    struct MotionScaling
    {
        double speed{0.5};
        double acceleration{0.5};
    };

    /**
     * @brief MoveIt side of the manipulation servers: one MoveGroupInterface per planning group, and the
     * setup, plan and execute steps of a motion. Knows nothing about the actions that use it.
     */
    class MoveArmInterface
    {
        public:
            using MoveGroup = moveit::planning_interface::MoveGroupInterface;
            using Plan = MoveGroup::Plan;
            /// @brief Sets the motion's target on the group; returns false if the target is invalid.
            using TargetSetter = std::function<bool(MoveGroup &)>;
            using PhaseCallback = std::function<void(MotionPhase)>;

            /**
             * @param groups planning groups to create
             * @param server_timeout [s] wait for move_group per attempt; also the planning time
             */
            MoveArmInterface(std::vector<std::string> groups, double server_timeout);

            /**
             * @brief Loads the robot model and creates the MoveGroupInterfaces.
             * @details Blocks up to @c server_timeout per group, so @p node must keep spinning in another
             * thread. Not valid from @p node's constructor.
             * @return false if move_group isn't reachable yet; call again to retry.
             */
            bool init(const rclcpp::Node::SharedPtr & node);

            bool ready() const { return ready_; }
            bool has_group(const std::string & group) const;
            std::size_t group_count() const { return move_groups_.size(); }

            /// @brief Sets the target with @p set_target, then the planning time and @p scaling.
            MotionResult setup(const std::string & group, const TargetSetter & set_target,
                               const MotionScaling & scaling);
            MotionResult plan(const std::string & group, Plan & plan);
            /// @brief Executes @p plan and blocks until it finishes.
            MotionResult execute(const std::string & group, const Plan & plan);
            /// @brief Stops the group's running execution, if any.
            void stop(const std::string & group);

            /**
             * @brief Runs setup(), plan() and execute(), stopping at the first failure.
             * @param on_phase called at the start of each phase
             */
            MotionResult move(const std::string & group, const TargetSetter & set_target,
                              const MotionScaling & scaling, const PhaseCallback & on_phase = {});

        private:
            MoveGroup * find(const std::string & group) const;

            std::vector<std::string> groups_;
            double server_timeout_;
            rclcpp::Logger logger_{rclcpp::get_logger("move_arm_interface")};

            std::atomic<bool> ready_{false}; ///< set once move_groups_ is filled
            moveit::core::RobotModelConstPtr robot_model_;
            std::map<std::string, std::shared_ptr<MoveGroup>> move_groups_;
    };

} // namespace bcn_manipulation
