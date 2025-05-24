// 
// Create by Jiangyong Hu on 2025/04/29
//

#include "mit_controller/FSM/PassiveBalanceTest.h"

#include "mit_controller/common/mathTools.h"
#include "rclcpp/logging.hpp"

PassiveBalanceTest::PassiveBalanceTest(CtrlComponent &ctrlComp) : FSMState(FSMStateName::PASSIVEBALANCE, "passive balance", ctrlComp),
                                                              estimator_(ctrlComp.estimator_),
                                                              robot_model_(ctrlComp.robot_model_),
                                                              wave_generator_(ctrl_comp_.wave_generator_),
                                                              balance_ctrl_(ctrlComp.balance_ctrl_),
                                                              rf_mpc_ctrl_(ctrlComp.rf_mpc_ctrl_) {
    // TODO: inits
    _xMax = 0.05;
    _xMin = -_xMax;
    _yMax = 0.05;
    _yMin = -_yMax;
    _zMax = 0.04;
    _zMin = -_zMax;
    _rollMax = 20 * M_PI / 180;
    _rollMin = -_rollMax;
    _pitchMax = 20 * M_PI / 180;
    _pitchMin = -_pitchMax;
    _yawMax = 20 * M_PI / 180;
    _yawMin = -_yawMax;

    Kpp = Vec3(150, 150, 150).asDiagonal();
    Kdp = Vec3(25, 25, 25).asDiagonal();
    Kpw = Vec3(200, 200, 200).asDiagonal();
    Kdw = Vec3(30, 30, 30).asDiagonal();

    Kp_swing_ = Vec3(400, 400, 400).asDiagonal();
    Kd_swing_ = Vec3(10, 10, 10).asDiagonal();

    dt_ = 1.0 / ctrl_comp_.frequency_;
}

void PassiveBalanceTest::enter() {
    // 读取参数
    pct_ = estimator_->getPosition();   // 当前位置
    vct_ = estimator_->getVelocity();   // 当前速度
    Rt_ = estimator_->getRotation();   // 当前姿态
    wt_body_ = estimator_->getGyro();   // 当前局部角速度
    wt_global_ = estimator_->getGyroGlobal();   // 当前全局角速度

    // 初始化期望位置、速度、姿态、角速度
    pcd_ = pct_;                        // 期望位置设为当前位置
    pcd_init_ = pct_;                    // 期望初始位置设为当前位置
    vcd_.setZero();                     // 期望速度设为0
    Rd_ = Rt_;                         // 期望姿态设为当前姿态
    Rd_init_ = Rt_;                    // 期望初始姿态设为当前姿态
    wd_body_.setZero();                 // 期望局部角速度设为0
    wd_global_.setZero();            // 期望角速度设为0

    for (int i = 0; i < 3; i++) {
        start_pos_FL[i] = ctrl_comp_.joint_position_state_interface_[i].get().get_value();
        start_pos_RR[i] = ctrl_comp_.joint_position_state_interface_[i + 9].get().get_value();
    }

    // ctrl_comp_.control_inputs_.command = 0;

    wave_generator_->status_ = WaveStatus::STANCE_ALL; // 待修改..
    // wave_generator_->status_ = WaveStatus::STANCE_Passive_Diagonal;
}

// 定义PassiveBalanceTest类的run()方法
void PassiveBalanceTest::run() {
    
    // 被动站立对角线平衡
    // const Vec34 pos_feet_ = estimator_->getFeetPos();
    // pcd_(0) = (pos_feet_(0, 1) + pos_feet_(0, 2)) / 2.0;
    // pcd_(1) = (pos_feet_(1, 1) + pos_feet_(1, 2)) / 2.0;

    pcd_(0) = pcd_init_(0) + invNormalize(ctrl_comp_.control_inputs_.ly, _xMin, _xMax); // W S
    pcd_(1) = pcd_init_(1) - invNormalize(ctrl_comp_.control_inputs_.lx, _yMin, _yMax); // A D
    pcd_(2) = pcd_init_(2) + invNormalize(ctrl_comp_.control_inputs_.ry, _zMin, _zMax); // I K

    const float roll = - invNormalize(ctrl_comp_.control_inputs_.roll, _rollMin, _rollMax);  // A D
    const float pitch = - invNormalize(ctrl_comp_.control_inputs_.pitch, _pitchMin, _pitchMax);  // W S
    const float yaw = - invNormalize(ctrl_comp_.control_inputs_.rx, _yawMin, _yawMax);  // J L

    // std::stringstream roll_ss, pitch_ss, yaw_ss;
    // roll_ss << roll;
    // pitch_ss << pitch;
    // yaw_ss << yaw;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "roll: %s", roll_ss.str().c_str());
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "pitch: %s", pitch_ss.str().c_str());
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "yaw: %s", yaw_ss.str().c_str());

    Rd_ = rotz(yaw) * roty(pitch) * rotx(roll) * Rd_init_;
    // Rd_ = rotz(yaw) * Rd_init_;

    for (int i = 0; i < 12; i++) {
        ctrl_comp_.joint_kp_command_interface_[i].get().set_value(0.8);
        ctrl_comp_.joint_kd_command_interface_[i].get().set_value(0.8);
    }

    // std::stringstream contact_ss;
    // contact_ss << wave_generator_->contact_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "contact: %s", contact_ss.str().c_str());

    calcTorque();

}

void PassiveBalanceTest::exit() {
    wave_generator_->status_ = WaveStatus::SWING_ALL;
}

FSMStateName PassiveBalanceTest::checkChange() {
    switch (ctrl_comp_.control_inputs_.command) {
        case 1:
            return FSMStateName::PASSIVE;
        case 2:
            return FSMStateName::FIXEDSTAND;
        default:
            return FSMStateName::PASSIVEBALANCE;
    }
}

void PassiveBalanceTest::calcTorque() {
    const auto B2G_Rotation = estimator_->getRotation();
    const RotMat G2B_Rotation = B2G_Rotation.transpose();

    const Vec3 pose_body = estimator_->getPosition();
    const Vec3 vel_body = estimator_->getVelocity();

    // expected body acceleration
    dd_pcd_ = Kpp * (pcd_ - pose_body) + Kdp * (vcd_ - vel_body);

    // expected body angular acceleration
    // d_wd_body_ = Kpw * rotMatToExp(Rd_ * G2B_Rotation) +
    //          Kdw * (wd_body_ - estimator_->getGyro());

    d_wd_body_ = Kpw * rotMatToExp(Rd_ * G2B_Rotation) +
             Kdw * (wd_body_ - estimator_->getGyroGlobal());

    // 获取足端相对质心的位置r1,r2,r3,r4
    const Vec34 pos_feet_2_body_global = estimator_->getFeetPos2Body();

    // 利用平衡控制器计算期望的足端力
    const Vec34 desired_force_feet_global = balance_ctrl_->calF(dd_pcd_, d_wd_body_, B2G_Rotation,
                                                        pos_feet_2_body_global, wave_generator_->contact_); 
    
    
    calcTrajectory(desired_force_feet_global);

    // force_feet_global 表示地面对机器人的作用力， -force_feet_global 表示机器人对地面的反作用力
    const Vec34 force_feet_global = - rf_mpc_ctrl_->calF(Xt_, Xd_, Ud_, dt_);

    
    // Get the estimated feet position&velocity in world frame
    // Vec34 pos_feet_global = estimator_->getFeetPos();
    // Vec34 vel_feet_global = estimator_->getFeetVel();
    
    // 被动站立
    // percent_ += 1 / duration_;
    // phase = std::tanh(percent_);
    // for (int i = 0; i < 3; i++) {
    //     // FL leg
    //     ctrl_comp_.joint_position_command_interface_[i].get().set_value(
    //         phase * target_pos_FL[i] + (1 - phase) * start_pos_FL[i]);
    //     ctrl_comp_.joint_velocity_command_interface_[i].get().set_value(0);
    //     ctrl_comp_.joint_torque_command_interface_[i].get().set_value(0);
    //     ctrl_comp_.joint_kp_command_interface_[i].get().set_value(
    //         phase * 20.0 + (1 - phase) * 30.0);
    //     ctrl_comp_.joint_kd_command_interface_[i].get().set_value(3.5);

    //     // RR leg
    //     ctrl_comp_.joint_position_command_interface_[i + 9].get().set_value
    //         (phase * target_pos_RR[i] + (1 - phase) * start_pos_RR[i]);
    //     ctrl_comp_.joint_velocity_command_interface_[i + 9].get().set_value(0);
    //     ctrl_comp_.joint_torque_command_interface_[i + 9].get().set_value(0);
    //     ctrl_comp_.joint_kp_command_interface_[i + 9].get().set_value
    //         (phase * 20.0 + (1 - phase) * 30.0);
    //     ctrl_comp_.joint_kd_command_interface_[i + 9].get().set_value(3.5);
    // }

    // if (percent_ >= 0.8)
    // {
    //     wave_generator_->status_ = WaveStatus::STANCE_Passive_Diagonal;
    // }

    // 摆动腿
    // for (int i(0); i < 4; ++i) {
    //     if (wave_generator_->contact_(i) == 0) { // swing foot
    //         force_feet_global.col(i) = 
    //             Kp_swing_ * (pos_feet_global_goal_.col(i) - pos_feet_global.col(i)) + 
    //             Kd_swing_ * (vel_feet_global_goal_.col(i) - vel_feet_global.col(i));
    //     }
    // }

    
    // G2B_Rotation 表示从全局坐标系到机器人坐标系的方向余弦矩阵
    const Vec34 force_feet_body = G2B_Rotation * force_feet_global; 
    // 计算关节力矩
    std::vector<KDL::JntArray> current_joints = robot_model_->current_joint_pos_;
    for (int i = 0; i < 4; i++) {
        if (wave_generator_->contact_(i) == 1) { // contact foot
            KDL::JntArray torque = robot_model_->getTorque(force_feet_body.col(i), i);
            for (int j = 0; j < 3; j++) {
                ctrl_comp_.joint_torque_command_interface_[i * 3 + j].get().set_value(torque(j));
                ctrl_comp_.joint_position_command_interface_[i * 3 + j].get().set_value(current_joints[i](j));
            }
        }
    }
}


void PassiveBalanceTest::calcTrajectory(Vec34 desired_force_feet_global) {
    int Horizon = rf_mpc_ctrl_->getHorizon();
    Xt_.resize(30); // Xt_ 向量大小为 30
    Xd_.resize(30, Horizon); // Xd_ 向量大小为 30 x Horizon
    Ud_.resize(12, Horizon); // Ud_ 向量大小为 12 x Horizon

    Xt_.setZero(); // Xt_ 向量初始化为 0
    Xd_.setZero(); // Xd_ 向量初始化为 0
    Ud_.setZero(); // Ud_ 向量初始化为 0

    // 填充 Xt_ 向量
    Xt_.segment(0, 3) = pct_;           // pct_ 填充 Xt_ 的前 3 个元素
    Xt_.segment(3, 3) = vct_;           // vct_ 填充 Xt_ 的 3-5 个元素
    Xt_.segment(6, 9) = Eigen::Map<const Eigen::VectorXd>(Rt_.data(), 9);  // Rt_（3x3 矩阵）映射为 9 个元素，填充 Xt_ 的 6-14 个元素
    Xt_.segment(15, 3) = wt_body_;      // wt_body_ 填充 Xt_ 的 15-17 个元素

    const Vec34 pos_feet = estimator_->getFeetPos(); // 获取足端位置
    Xt_.segment(18, 12) = Eigen::Map<const Eigen::VectorXd>(pos_feet.data(), 12);  // 足端位置映射为 12 个元素，填充 Xt_ 的 18-29 个元素

    // 填充 Xd_ 向量
    Vec3 pcd_i;
    Vec3 vcd_i;
    Vec3 ead_i;
    Vec3 wcd_i;
    RotMat Rd_i;
    Vec34 pos_feet_i;
    for (int i = 0; i < Horizon; i++) {
        
        // 线性运动
        pcd_i.setZero();
        vcd_i.setZero();
        // 角度运动
        ead_i.setZero();
        wcd_i.setZero();

        // for (int j = 0; j < 3; j++) {
        //     if (dt_ * i < vcd_(j) /  dd_pcd_(j)) { // 匀加速运动阶段
        //         vcd_i(j) = dd_pcd_(j) * dt_ * i; // 参考速度线性增加；
        //         pcd_i(j) = 1/2 * dd_pcd_(j) * pow(dt_ * i, 2); // 匀加速位置；
        //     }
        //     else{ // 匀速运动阶段
        //         vcd_i(j) = vcd_(j); // 参考速度保持不变；
        //         pcd_i(j) = vcd_(j) * dt_ * i - 0.5 * vcd_(j) * vcd_(j) / dd_pcd_(j); // 匀速位置；
        //     }
        // }

        // for (int j = 0; j < 3; j++) {
        //     wcd_i(j) = d_wd_body_(j) * dt_ * i;
        //     ead_i(j) = 1/2 * d_wd_body_(j) * pow(dt_ * i, 2);
        //     if (ead_i(j) > wd_body_(j))
        //     {
        //         wcd_i(j) = 0;
        //         ead_i(j) = wd_body_(j);
        //     }
        // }

        // Rd_i = Exp(ead_i);

        pcd_i = pcd_;
        Rd_i = Rd_;

        pos_feet_i = pos_feet; // 期望足端位置，其实应该更新的
        Xd_.block<3, 1>(0, i) = pcd_i;  // pcd_i 填充 Xd_ 的前 3 列
        Xd_.block<3, 1>(3, i) = vcd_i;  // vcd_i 填充 Xd_ 的 3-5 列
        Xd_.block<9, 1>(6, i) = Eigen::Map<const Eigen::VectorXd>(Rd_i.data(), 9);  // Rd_i（3x3 矩阵）映射为 9 个元素，填充 Xd_ 的 6-14 列
        Xd_.block<3, 1>(15, i) = wcd_i;  // wcd_i 填充 Xd_ 的 15-17 列
        Xd_.block<12, 1>(18, i) = Eigen::Map<const Eigen::VectorXd>(pos_feet_i.data(), 12);  // pos_feet_i（4x3 矩阵）映射为 12 个元素，填充 Xd_ 的 18-29 列       
        
        // 期望力矩
        for (int j(0); j < 4; ++j)
        {
            Ud_.block<3, 1>(3 * j, i) = desired_force_feet_global.col(j); // desired_force_feet_global 填充 Ud_ 的 3-12 列
        }
        
    }
}