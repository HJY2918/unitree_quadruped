//
// Created by tlab-uav on 24-9-6.
//

#ifndef QUADRUPEDCONTROLLER_H
#define QUADRUPEDCONTROLLER_H

#include <controller_interface/controller_interface.hpp>
#include <std_msgs/msg/string.hpp>
#include <unitree_guide_controller/FSM/FSMState.h>
#include <unitree_guide_controller/common/enumClass.h>

#include "FSM/StateBalanceTest.h"
#include "FSM/StateFixedDown.h"
#include "FSM/StateFixedStand.h"
#include "FSM/StateFreeStand.h"
#include "FSM/StatePassive.h"
#include "FSM/StateSwingTest.h"
#include "FSM/StateTrotting.h"

namespace unitree_guide_controller {
    struct FSMStateList {
        std::shared_ptr<FSMState> invalid;              // 无效状态
        std::shared_ptr<StatePassive> passive;          // 被动状态
        std::shared_ptr<StateFixedDown> fixedDown;      // 固定蹲下
        std::shared_ptr<StateFixedStand> fixedStand;    // 固定站立
        std::shared_ptr<StateFreeStand> freeStand;      // 自由站立
        std::shared_ptr<StateTrotting> trotting;        // 小跑步态

        std::shared_ptr<StateSwingTest> swingTest;      // 摆腿测试
        std::shared_ptr<StateBalanceTest> balanceTest;  // 平衡测试
    }; // 状态机状态列表

    //  UnitreeGuideController 类继承自 ROS2 控制器接口（ControllerInterface），负责实现具体的控制逻辑
    class UnitreeGuideController final : public controller_interface::ControllerInterface {
    public:
        // 构造函数，初始化 UnitreeGuideController 类
        CONTROLLER_INTERFACE_PUBLIC
        UnitreeGuideController() = default;

        //  配置命令接口，定义控制器使用哪些命令接口
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;

        //  配置状态接口，定义控制器使用哪些状态接口
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;

        // 更新函数，在每个控制循环中调用，用户可以在此处实现控制算法
        // `time` 参数表示当前的 ROS 时间，`period` 参数表示控制器的更新周期
        // TODO: 用户需要在此实现控制器的核心控制逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::return_type update(
            const rclcpp::Time &time, const rclcpp::Duration &period) override;

        // 初始化回调函数，通常在控制器加载时调用
        // TODO: 用户可以在此函数中完成控制器的初始化工作
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_init() override;

        // 配置回调函数，通常在生命周期节点配置状态时调用
        // TODO: 用户可以在此处实现控制器配置相关的逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_configure(
            const rclcpp_lifecycle::State &previous_state) override;

        // 激活回调函数，当控制器进入“激活”状态时调用
        // TODO: 用户可以在此处准备控制器进入工作状态
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_activate(
            const rclcpp_lifecycle::State &previous_state) override;

        // 停用回调函数，当控制器进入“停用”状态时调用
        // TODO: 用户可以在此处实现控制器的停用逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_deactivate(
            const rclcpp_lifecycle::State &previous_state) override;

        // 清理回调函数，当控制器进入“清理”状态时调用
        // TODO: 用户可以在此处实现控制器的清理逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_cleanup(
            const rclcpp_lifecycle::State &previous_state) override;

        // 错误回调函数，当控制器进入“错误”状态时调用
        // TODO: 用户可以在此处实现控制器的错误处理逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_error(
            const rclcpp_lifecycle::State &previous_state) override;

        // 停机回调函数，当控制器进入“停机”状态时调用
        // TODO: 用户可以在此处实现控制器的停机逻辑
        CONTROLLER_INTERFACE_PUBLIC
        controller_interface::CallbackReturn on_shutdown(
            const rclcpp_lifecycle::State &previous_state) override;

        // 控制器组件，用于管理控制器的状态和命令接口
        CtrlComponent ctrl_comp_;

    protected:
        std::vector<std::string> joint_names_;
        std::vector<std::string> command_interface_types_;
        std::vector<std::string> state_interface_types_;

        std::string imu_name_;
        std::string base_name_;
        std::string command_prefix_;
        std::vector<std::string> imu_interface_types_;
        std::vector<std::string> feet_names_;

        // 命令订阅者，用于接收控制输入
        rclcpp::Subscription<control_input_msgs::msg::Inputs>::SharedPtr control_input_subscription_;
        // 机器人描述订阅者，用于接收机器人描述信息
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_subscription_;

        // 控制器命令接口映射，用于将命令接口与命令类型关联
        std::unordered_map<
            std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface> > *>
        command_interface_map_ = {
            {"effort", &ctrl_comp_.joint_torque_command_interface_},
            {"position", &ctrl_comp_.joint_position_command_interface_},
            {"velocity", &ctrl_comp_.joint_velocity_command_interface_},
            {"kp", &ctrl_comp_.joint_kp_command_interface_},
            {"kd", &ctrl_comp_.joint_kd_command_interface_}
        };

        FSMMode mode_ = FSMMode::NORMAL;
        std::string state_name_;
        FSMStateName next_state_name_ = FSMStateName::INVALID;
        FSMStateList state_list_;
        std::shared_ptr<FSMState> current_state_;
        std::shared_ptr<FSMState> next_state_;

        std::chrono::time_point<std::chrono::steady_clock> last_update_time_;
        double update_frequency_;

        std::shared_ptr<FSMState> getNextState(FSMStateName stateName) const;

        //  状态接口映射，用于将状态接口与状态类型关联
        std::unordered_map<
            std::string, std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface> > *>
        state_interface_map_ = {
            {"position", &ctrl_comp_.joint_position_state_interface_},
            {"effort", &ctrl_comp_.joint_effort_state_interface_},
            {"velocity", &ctrl_comp_.joint_velocity_state_interface_}
        };
    };
}


#endif //QUADRUPEDCONTROLLER_H
