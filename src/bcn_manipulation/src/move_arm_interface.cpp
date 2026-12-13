#include "bcn_manipulation/move_arm_interface.hpp"

#include <moveit/robot_model_loader/robot_model_loader.hpp>

namespace bcn_manipulation
{
    const char * to_string(MotionPhase phase)
    {
        switch (phase) {
        case MotionPhase::kSettingUp:
            return "settingup";
        case MotionPhase::kPlanning:
            return "planning";
        case MotionPhase::kExecuting:
            return "executing";
        }
        return "unknown";
    }

    MoveArmInterface::MoveArmInterface(std::vector<std::string> groups, double server_timeout)
    : groups_(std::move(groups)), server_timeout_(server_timeout)
    {
    }

    bool MoveArmInterface::init(const rclcpp::Node::SharedPtr & node)
    {
        if (ready_) {
            return true;
        }
        logger_ = node->get_logger();

        robot_model_ = robot_model_loader::RobotModelLoader(node).getModel();
        if (!robot_model_) {
            RCLCPP_WARN(logger_, "Could not load the robot model, retrying");
            return false;
        }

        try {
            for (const auto & group : groups_) {
                MoveGroup::Options opt(group);
                opt.robot_model = robot_model_;
                move_groups_[group] = std::make_shared<MoveGroup>(
                    node, opt, nullptr, rclcpp::Duration::from_seconds(server_timeout_));
            }
        } catch (const std::exception & e) {
            RCLCPP_WARN(logger_, "Failed to create MoveGroupInterface, retrying: %s", e.what());
            move_groups_.clear();
            return false;
        }

        ready_ = true;
        return true;
    }

    bool MoveArmInterface::has_group(const std::string & group) const
    {
        return find(group) != nullptr;
    }

    MoveArmInterface::MoveGroup * MoveArmInterface::find(const std::string & group) const
    {
        if (!ready_) {
            return nullptr;
        }
        const auto it = move_groups_.find(group);
        return it == move_groups_.end() ? nullptr : it->second.get();
    }

    MotionResult MoveArmInterface::setup(
        const std::string & group, const TargetSetter & set_target, const MotionScaling & scaling)
    {
        MotionResult result;
        result.phase = MotionPhase::kSettingUp;
        auto * move_group = find(group);
        if (!move_group) {
            result.message = "Planning group '" + group + "' is not available";
            return result;
        }
        if (!set_target(*move_group)) {
            result.message = "Invalid target for group '" + group + "'";
            return result;
        }
        move_group->setPlanningTime(server_timeout_);
        move_group->setMaxVelocityScalingFactor(scaling.speed);
        move_group->setMaxAccelerationScalingFactor(scaling.acceleration);
        result.success = true;
        return result;
    }

    MotionResult MoveArmInterface::plan(const std::string & group, Plan & plan)
    {
        MotionResult result;
        result.phase = MotionPhase::kPlanning;
        auto * move_group = find(group);
        if (!move_group) {
            result.message = "Planning group '" + group + "' is not available";
            return result;
        }
        const auto error_code = move_group->plan(plan);
        result.success = static_cast<bool>(error_code);
        result.error_code = moveit::core::errorCodeToString(error_code);
        result.message = result.success ? "Planned" : "Planning failed: " + result.error_code;
        return result;
    }

    MotionResult MoveArmInterface::execute(const std::string & group, const Plan & plan)
    {
        MotionResult result;
        result.phase = MotionPhase::kExecuting;
        auto * move_group = find(group);
        if (!move_group) {
            result.message = "Planning group '" + group + "' is not available";
            return result;
        }
        const auto error_code = move_group->execute(plan);
        result.success = static_cast<bool>(error_code);
        result.error_code = moveit::core::errorCodeToString(error_code);
        result.message = result.success ? "Executed" : "Execution failed: " + result.error_code;
        return result;
    }

    void MoveArmInterface::stop(const std::string & group)
    {
        const auto it = move_groups_.find(group);
        if (it != move_groups_.end()) {
            it->second->stop();
        }
    }

    MotionResult MoveArmInterface::move(
        const std::string & group, const TargetSetter & set_target, const MotionScaling & scaling,
        const PhaseCallback & on_phase)
    {
        const auto notify = [&on_phase](MotionPhase phase) {
            if (on_phase) {
                on_phase(phase);
            }
        };

        notify(MotionPhase::kSettingUp);
        auto result = setup(group, set_target, scaling);
        if (!result) {
            RCLCPP_ERROR(logger_, "%s", result.message.c_str());
            return result;
        }

        Plan motion_plan;
        notify(MotionPhase::kPlanning);
        result = plan(group, motion_plan);
        if (!result) {
            RCLCPP_ERROR(logger_, "%s", result.message.c_str());
            return result;
        }

        notify(MotionPhase::kExecuting);
        result = execute(group, motion_plan);
        if (!result) {
            RCLCPP_ERROR(logger_, "%s", result.message.c_str());
        }
        return result;
    }

} // namespace bcn_manipulation
