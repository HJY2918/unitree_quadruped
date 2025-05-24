//
// Created by tlab-uav on 24-9-18.
//

#include "mit_controller/FSM/StateTrotting.h"

#include <mit_controller/common/mathTools.h>


StateTrotting::StateTrotting(CtrlComponent &ctrlComp) : FSMState(FSMStateName::TROTTING, "trotting", ctrlComp),
                                                        estimator_(ctrlComp.estimator_),// CtrlComponent 对象中的 estimator_ 成员（也是一个智能指针）赋值给 StateTrotting 类中的 estimator_ 成员
                                                        robot_model_(ctrlComp.robot_model_),
                                                        balance_ctrl_(ctrlComp.balance_ctrl_),
                                                        convex_mpc_ctrl_(ctrlComp.convex_mpc_ctrl_),
                                                        rf_mpc_ctrl_(ctrlComp.rf_mpc_ctrl_),
                                                        wave_generator_(ctrl_comp_.wave_generator_),
                                                        gait_generator_(ctrlComp) {
    gait_height_ = 0.1;
    
    Kpp = Vec3(70, 70, 70).asDiagonal();
    Kdp = Vec3(10, 10, 10).asDiagonal();
    kp_w_ = 780;
    Kd_w_ = Vec3(70, 70, 70).asDiagonal();

    Kp_swing_ = Vec3(400, 400, 400).asDiagonal();
    Kd_swing_ = Vec3(10, 10, 10).asDiagonal();

    v_x_limit_ << -0.4, 0.4;
    v_y_limit_ << -0.3, 0.3;
    w_yaw_limit_ << -0.5, 0.5;
    dt_ = 1.0 / ctrl_comp_.frequency_;
}

void StateTrotting::enter() {
     // 初始化操作
    pcd_ = estimator_->getPosition();   // 期望位置先设为当前位置
    pcd_(2) = -estimator_->getFeetPos2Body()(2, 0); //  ？？
    v_cmd_body_.setZero();              // 期望速度设为0
    yaw_cmd_ = estimator_->getYaw();    // 期望角度设为当前角度
    Rd = rotz(yaw_cmd_);                // 期望角度旋转矩阵
    w_cmd_global_.setZero();            // 期望角速度设为0

    ctrl_comp_.control_inputs_.command = 0; // control_input_msgs, commond为0，表示invalid
    gait_generator_.restart();  // 还没仔细看其实现，------------
}


void StateTrotting::run() {
    pos_body_ = estimator_->getPosition();  // Body Position
    vel_body_ = estimator_->getVelocity();  // Body Velocity

    B2G_RotMat = estimator_->getRotation(); // Body to Global Rotation Matrix 身体相对全局的旋转矩阵
    G2B_RotMat = B2G_RotMat.transpose();
    
    switch (ctrl_mode)
    {
        case 0:
        {
            break;
        }
        case 1:
        {
            // Convex MPC rpy
            rpy_ = estimator_->getrpy(); // 获取当前姿态角
            R_yaw = rotz(rpy_(2)); // 获取当前yaw角旋转矩阵
            w_global_ = estimator_->getGyroGlobal(); // 获取当前角速度
            // x0_ = Vec13(pc_, rpy_, d_pc, d_wb,g);  初始状态向量
            x0_ << rpy_, pos_body_, w_global_, vel_body_, -9.81;
            break;
        }
        case 2:
        {
            w_body_ = estimator_->getGyro(); // 获取当前角速度
            break;
        }
        default:
        {
            break;
        }
    }
    
    
    getUserCmd();  // 获取用户输入的期望速度v_cmd_body_和期望角速度d_yaw_cmd_，《局部坐标系下表示》； 缺陷：只能改变yaw角度，且不能改变高度
    calcCmd();     // 计算期望的速度vel_target_，期望位置pcd_, 和期望的角度w_cmd_global_《全局坐标系下表示》

    gait_generator_.setGait(vel_target_.segment(0, 2), w_cmd_global_(2), gait_height_); // 设置步态参数，包括速度、角速度、步态高度
    gait_generator_.generate(pos_feet_global_goal_, vel_feet_global_goal_);             // 生成期望的足部位置pos_feet_global_goal_和速度vel_feet_global_goal_

    calcTau(); // 力控：计算期望的力矩， 这里要替换成MPC控制, 
    calcQQd(); // 位控：根据足端期望位置和速度计算期望的关节角度q和角速度qd，用于伺服电机控制


    // 判断是否需要摆动腿，根据给定的期望速度进行判断
    if (checkStepOrNot()) {
        wave_generator_->status_ = WaveStatus::WAVE_ALL;    // 摆动所有腿，根据步态参数交替触底，腾空
    } else {
        wave_generator_->status_ = WaveStatus::STANCE_ALL; // 站立所有腿，四条腿始终接触地面
    }

    calcGain(); // 用于伺服电机控制
}

void StateTrotting::exit() {
    wave_generator_->status_ = WaveStatus::SWING_ALL;
}

FSMStateName StateTrotting::checkChange() {
    switch (ctrl_comp_.control_inputs_.command) {
        case 1:
            return FSMStateName::PASSIVE;
        case 2:
            return FSMStateName::FIXEDSTAND;
        default:
            return FSMStateName::TROTTING;
    }
}

void StateTrotting::getUserCmd() {
    /* Movement */
    v_cmd_body_(0) = invNormalize(ctrl_comp_.control_inputs_.ly, v_x_limit_(0), v_x_limit_(1));
    v_cmd_body_(1) = -invNormalize(ctrl_comp_.control_inputs_.lx, v_y_limit_(0), v_y_limit_(1));
    v_cmd_body_(2) = 0;

    /* Turning */
    d_yaw_cmd_ = -invNormalize(ctrl_comp_.control_inputs_.rx, w_yaw_limit_(0), w_yaw_limit_(1));
    d_yaw_cmd_ = 0.9 * d_yaw_cmd_past_ + (1 - 0.9) * d_yaw_cmd_;
    d_yaw_cmd_past_ = d_yaw_cmd_;
}

void StateTrotting::calcCmd() {
    /* Movement */
    vel_target_ = B2G_RotMat * v_cmd_body_;

    // 限制速度，位置
    vel_target_(0) =
            saturation(vel_target_(0), Vec2(vel_body_(0) - 0.2, vel_body_(0) + 0.2));
    vel_target_(1) =
            saturation(vel_target_(1), Vec2(vel_body_(1) - 0.2, vel_body_(1) + 0.2));

    pcd_(0) = saturation(pcd_(0) + vel_target_(0) * dt_,
                         Vec2(pos_body_(0) - 0.05, pos_body_(0) + 0.05));
    pcd_(1) = saturation(pcd_(1) + vel_target_(1) * dt_,
                         Vec2(pos_body_(1) - 0.05, pos_body_(1) + 0.05));

    vel_target_(2) = 0;

    /* Turning */
    yaw_cmd_ = yaw_cmd_ + d_yaw_cmd_ * dt_;
    Rd = rotz(yaw_cmd_);
    w_cmd_global_(2) = d_yaw_cmd_;

}

void StateTrotting::calcTau() {
    // body位置误差
    pos_error_ = pcd_ - pos_body_;
    // body速度误差
    vel_error_ = vel_target_ - vel_body_;

    //  PD控制率，计算期望的body加速度, 和期望的角加速度
    /*
        [ddpc_d] = [Kpp*(pcd-pc)+Kdp*(vc-vc_d)]
        [dwb_d ] = [Kpw*log(Rd*R^T)+Kdw*(wbd-w)]  --- (2)
    */
    dd_pcd = Kpp * pos_error_ + Kdp * vel_error_;
    d_wbd = kp_w_ * rotMatToExp(Rd * G2B_RotMat) +
                 Kd_w_ * (w_cmd_global_ - estimator_->getGyroGlobal());


    // 约束加速度范围，不能太大
    dd_pcd(0) = saturation(dd_pcd(0), Vec2(-3, 3));
    dd_pcd(1) = saturation(dd_pcd(1), Vec2(-3, 3));
    dd_pcd(2) = saturation(dd_pcd(2), Vec2(-5, 5));

    d_wbd(0) = saturation(d_wbd(0), Vec2(-40, 40));
    d_wbd(1) = saturation(d_wbd(1), Vec2(-40, 40));
    d_wbd(2) = saturation(d_wbd(2), Vec2(-10, 10));

    // 计算estimated的四条足端相对于body的位置in world frame
    const Vec34 pos_feet_body_global = estimator_->getFeetPos2Body();
    
    switch (ctrl_mode)
    {
        case 0:
        {
            // 平衡控制器Balance Controller, 计算期望的足端力F*, in global frame
            force_feet_global =
                    -balance_ctrl_->calF(dd_pcd, d_wbd, B2G_RotMat, pos_feet_body_global, wave_generator_->contact_);
            break;
        }
        case 1:
        {
            // cMPC控制器
            force_feet_global =
            -convex_mpc_ctrl_->calF(x0_,vel_target_, w_cmd_global_, R_yaw, B2G_RotMat, pos_feet_body_global, wave_generator_->contact_, dt_);
            break;
        }
        case 2:
        {

            calcTrajectory();

            // force_feet_global 表示地面对机器人的作用力， -force_feet_global 表示机器人对地面的反作用力
            force_feet_global = - rf_mpc_ctrl_->calF(Xt_, Xd_, Ud_, dt_);
            break;
        }
        default:
        {
            force_feet_global.setZero();
            break;
        }
    }


    // Get the estimated feet position&velocity in world frame
    Vec34 pos_feet_global = estimator_->getFeetPos();
    Vec34 vel_feet_global = estimator_->getFeetVel();

    // Swing Leg Control, 计算摆动腿的力，global frame
    for (int i(0); i < 4; ++i) {
        if (wave_generator_->contact_(i) == 0) { // swing foot
            force_feet_global.col(i) =
                Kp_swing_ * (pos_feet_global_goal_.col(i) - pos_feet_global.col(i)) +
                Kd_swing_ * (vel_feet_global_goal_.col(i) - vel_feet_global.col(i));
        }
    }

    // 将期望的足端力转换到body frame
    Vec34 force_feet_body_ = G2B_RotMat * force_feet_global;

    
    //  std::vector<KDL::JntArray> current_joints = robot_model_->current_joint_pos_; 
    for (int i = 0; i < 4; i++) {
        /*
            tau_i = J_i^T * F
        */
        KDL::JntArray torque = robot_model_->getTorque(force_feet_body_.col(i), i);
        for (int j = 0; j < 3; j++) {
            ctrl_comp_.joint_torque_command_interface_[i * 3 + j].get().set_value(torque(j));
        }
    }
}

void StateTrotting::calcQQd() {
    // 足端相对于身体的位姿p，M
    const std::vector<KDL::Frame> pos_feet_body = robot_model_->getFeet2BPositions();

    // 足端的目标位置、速度（全局坐标系）
    Vec34 pos_feet_target, vel_feet_target;
    // 表示到body坐标系，足端相对于身体的位置、速度
    for (int i(0); i < 4; ++i) {
        pos_feet_target.col(i) = G2B_RotMat * (pos_feet_global_goal_.col(i) - pos_body_);
        vel_feet_target.col(i) = G2B_RotMat * (vel_feet_global_goal_.col(i) - vel_body_);
    }

    // 根据足端位置、速度，计算期望的关节位置、速度
    Vec12 q_goal = robot_model_->getQ(pos_feet_target);
    Vec12 qd_goal = robot_model_->getQd(pos_feet_body, vel_feet_target);
    for (int i = 0; i < 12; i++) {
        ctrl_comp_.joint_position_command_interface_[i].get().set_value(q_goal(i)); // 设置期望的关节位置
        ctrl_comp_.joint_velocity_command_interface_[i].get().set_value(qd_goal(i));// 设置期望的关节速度
    }
}

void StateTrotting::calcGain() const {
    for (int i(0); i < 4; ++i) {
        if (wave_generator_->contact_(i) == 0) {
            // swing gain
            for (int j = 0; j < 3; j++) {
                ctrl_comp_.joint_kp_command_interface_[i * 3 + j].get().set_value(3); // 设置关节的kp=3
                ctrl_comp_.joint_kd_command_interface_[i * 3 + j].get().set_value(2); // 设置关节的kd=2
            }
        } else {
            // contact gain
            for (int j = 0; j < 3; j++) {
                ctrl_comp_.joint_kp_command_interface_[i * 3 + j].get().set_value(0.8); // 设置关节的kp=0.8
                ctrl_comp_.joint_kd_command_interface_[i * 3 + j].get().set_value(0.8); // 设置关节的kd=0.8
            }
        }
    }
}

// check if the robot is in the state of stepping
bool StateTrotting::checkStepOrNot() {
    // 满足以下4个任意条件之一，则摆动腿. 1. 期望速度不为0；2. 期望位置误差不为0；3. 期望速度误差不为0；4. 期望角速度不为0
    if (fabs(v_cmd_body_(0)) > 0.03 || fabs(v_cmd_body_(1)) > 0.03 ||
        fabs(pos_error_(0)) > 0.08 || fabs(pos_error_(1)) > 0.08 ||
        fabs(vel_error_(0)) > 0.05 || fabs(vel_error_(1)) > 0.05 ||
        fabs(d_yaw_cmd_) > 0.20) {
        return true;
    }
    return false;
}

void StateTrotting::calcTrajectory() {
    int Horizon = rf_mpc_ctrl_->getHorizon();
    // Eigen::MatrixXd contacts(4, Horizon);
    Eigen::MatrixXd contacts(4, Horizon);
    contacts = wave_generator_->calFSMContacts(dt_, Horizon, wave_generator_->status_); // 计算接触状态
    VecInt4 contact_i;
    Vec34 desired_force_feet_global;

    Vec34 r_global = estimator_->getFeetPos2Body(); // 最好给rd

    Xt_.resize(30); // Xt_ 向量大小为 30
    Xd_.resize(30, Horizon); // Xd_ 向量大小为 30 x Horizon
    Ud_.resize(12, Horizon); // Ud_ 向量大小为 12 x Horizon

    Xt_.setZero(); // Xt_ 向量初始化为 0
    Xd_.setZero(); // Xd_ 向量初始化为 0
    Ud_.setZero(); // Ud_ 向量初始化为 0

    // 填充 Xt_ 向量
    Xt_.segment(0, 3) = pos_body_;           // pct_ 填充 Xt_ 的前 3 个元素
    Xt_.segment(3, 3) = vel_body_;           // vct_ 填充 Xt_ 的 3-5 个元素
    Xt_.segment(6, 9) = Eigen::Map<const Eigen::VectorXd>(B2G_RotMat.data(), 9);  // Rt_（3x3 矩阵）映射为 9 个元素，填充 Xt_ 的 6-14 个元素
    Xt_.segment(15, 3) = w_body_;      // wt_body_ 填充 Xt_ 的 15-17 个元素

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
        contact_i = contacts.col(i).cast<int>();
        // 线性运动
        pcd_i.setZero();
        vcd_i.setZero();
        // 角度运动
        ead_i.setZero();
        wcd_i.setZero();

        // double accd = 1.0; // 加速度
        for (int j = 0; j < 3; j++) {
            if (dt_ * i < vel_target_(j) /  dd_pcd(j)) { // 匀加速运动阶段
                vcd_i(j) = dd_pcd(j) * dt_ * i; // 参考速度线性增加；
                pcd_i(j) = 1/2 * dd_pcd(j) * pow(dt_ * i, 2); // 匀加速位置；
            }
            else{ // 匀速运动阶段
                vcd_i(j) = vel_target_(j); // 参考速度保持不变；
                pcd_i(j) = vel_target_(j) * dt_ * i - 0.5 * vel_target_(j) * vel_target_(j) / dd_pcd(j); // 匀速位置；
            }
        }

        // Vec3 d_wd_body_(0,0,0.5);
        for (int j = 0; j < 3; j++) {
            wcd_i(j) = d_wbd(j) * dt_ * i;
            ead_i(j) = 1/2 * d_wbd(j) * pow(dt_ * i, 2);
            if (ead_i(j) > w_cmd_global_(j))
            {
                wcd_i(j) = 0;
                ead_i(j) = w_cmd_global_(j);
            }
        }

        Rd_i = Exp(ead_i);

        // pcd_i = pcd_;
        // Rd_i = Rd;

        pos_feet_i = pos_feet; // 期望足端位置，其实应该更新的
        Xd_.block<3, 1>(0, i) = pcd_i;  // pcd_i 填充 Xd_ 的前 3 列
        Xd_.block<3, 1>(3, i) = vcd_i;  // vcd_i 填充 Xd_ 的 3-5 列
        Xd_.block<9, 1>(6, i) = Eigen::Map<const Eigen::VectorXd>(Rd_i.data(), 9);  // Rd_i（3x3 矩阵）映射为 9 个元素，填充 Xd_ 的 6-14 列
        Xd_.block<3, 1>(15, i) = wcd_i;  // wcd_i 填充 Xd_ 的 15-17 列
        Xd_.block<12, 1>(18, i) = Eigen::Map<const Eigen::VectorXd>(pos_feet_i.data(), 12);  // pos_feet_i（4x3 矩阵）映射为 12 个元素，填充 Xd_ 的 18-29 列       
        
        // RF-MPC控制器
        desired_force_feet_global = balance_ctrl_->calF(dd_pcd, d_wbd, B2G_RotMat,
            r_global, contact_i); // 计算期望力
        // 期望力矩
        for (int j(0); j < 4; ++j)
        {
            Ud_.block<3, 1>(3 * j, i) = desired_force_feet_global.col(j); // desired_force_feet_global 填充 Ud_ 的 3-12 列
        }
        
    }
}
