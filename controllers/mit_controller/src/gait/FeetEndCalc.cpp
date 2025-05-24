//
// Created by biao on 24-9-18.
//

#include "mit_controller/gait/FeetEndCalc.h"

#include "mit_controller/control/CtrlComponent.h"

//FeetEndCal类： 计算当前机器人状态下目标落脚点坐标。

FeetEndCalc::FeetEndCalc(CtrlComponent &ctrl_component) : ctrl_component_(ctrl_component),
                                                          robot_model_(ctrl_component.robot_model_),
                                                          estimator_(ctrl_component.estimator_) {
    k_x_ = 0.005;
    k_y_ = 0.005;
    k_yaw_ = 0.005;
}

void FeetEndCalc::init() {
    t_stance_ = ctrl_component_.wave_generator_->get_t_stance();
    t_swing_ = ctrl_component_.wave_generator_->get_t_swing();

    // 获取脚部位置
    Vec34 feet_pos_body = estimator_->getFeetPos2Body();
    // Vec34 feet_pos_body = robot_model_.feet_pos_normal_stand_;
    for (int i(0); i < 4; ++i) {
        // 计算脚部位置到重心的平面半径（从z轴往下看）  sqrt(pos_feet_i(x)^2 + pos_feet_i(y)^2)
        feet_radius_(i) =
                sqrt(pow(feet_pos_body(0, i), 2) + pow(feet_pos_body(1, i), 2));
        // 计算脚部初始角度theta0 =  atan2(pos_feet_i(y), pos_feet_i(x))
        feet_init_angle_(i) = atan2(feet_pos_body(1, i), feet_pos_body(0, i));
    }
}

Vec3 FeetEndCalc::calcFootPos(const int index, Vec2 vxy_goal_global, const double d_yaw_global, const double phase) {
    // Raibert 启发式落脚点计算， 参考王兴兴《四足机器人运动控制》
    // p_{step,i} = p_{body} + v_{body} * (1 - phase) * t_{swing} + v_{body} * t_{stance} / 2 + k * (v_{body} - vd_{body})
    Vec3 body_vel_global = estimator_->getVelocity();
    Vec3 next_step;

    next_step(0) = body_vel_global(0) * (1 - phase) * t_swing_ +
                   body_vel_global(0) * t_stance_ / 2 +
                   k_x_ * (body_vel_global(0) - vxy_goal_global(0)); // 王兴兴(9.7)式 落脚点x坐标
    next_step(1) = body_vel_global(1) * (1 - phase) * t_swing_ +
                   body_vel_global(1) * t_stance_ / 2 +
                   k_y_ * (body_vel_global(1) - vxy_goal_global(1)); // 王兴兴(9.7)式 落脚点y坐标
    next_step(2) = 0;  // 落脚点z坐标，始终为0

    const double yaw = estimator_->getYaw();
    const double d_yaw = estimator_->getDYaw();
    const double next_yaw = d_yaw * (1 - phase) * t_swing_ + d_yaw * t_stance_ / 2 +
                            k_yaw_ * (d_yaw_global - d_yaw); // 王兴兴(9.8)式 期望旋转夹角

    next_step(0) +=
            feet_radius_(index) * cos(yaw + feet_init_angle_(index) + next_yaw); 
    next_step(1) +=
            feet_radius_(index) * sin(yaw + feet_init_angle_(index) + next_yaw);  // 王兴兴(9.10)式 综合平动和转动的落脚点坐标

    Vec3 foot_pos = estimator_->getPosition() + next_step;
    foot_pos(2) = 0.0; // z坐标始终为0


    // 限制落脚点范围, 防止机器人摔倒
    double limit = 0.15;
    if (foot_pos(0) > limit) {
        foot_pos(0) = limit;
    } else if (foot_pos(0) < -limit) {
        foot_pos(0) = -limit;
    }
    if (foot_pos(1) > limit) {
        foot_pos(1) = limit;
    } else if (foot_pos(1) < -limit) {
        foot_pos(1) = -limit;
    }

    return foot_pos;
}
