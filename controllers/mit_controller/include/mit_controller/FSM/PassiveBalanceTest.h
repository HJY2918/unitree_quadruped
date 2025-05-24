// 
// Create by Jiangyong Hu on 2025/04/29
//

#ifndef PASSIVEBALANCETEST_H
#define PASSIVEBALANCETEST_H

#include "FSMState.h"
#include <rclcpp/time.hpp>

class PassiveBalanceTest final : public FSMState{
public:
    explicit PassiveBalanceTest(CtrlComponent &ctrlComp);

    void enter() override;

    void run() override;

    void exit() override;

    FSMStateName checkChange() override;

private:

    void calcTorque();

    std::shared_ptr<Estimator> &estimator_;             
    std::shared_ptr<QuadrupedRobot> &robot_model_;
    std::shared_ptr<WaveGenerator> &wave_generator_;
    // 平衡控制器
    std::shared_ptr<BalanceCtrl> &balance_ctrl_;
    // RFMPC控制器
    std::shared_ptr<RFMPCCtrl> &rf_mpc_ctrl_;
    

    // Robot State
    Vec3 pct_, vct_;
    RotMat Rt_;
    Vec3 wt_body_;
    Vec3 wt_global_;
    

    // Robot command
    Vec3 pcd_, vcd_, pcd_init_;
    RotMat Rd_ , Rd_init_;
    // double yaw_cmd_{}, d_yaw_cmd_{}, d_yaw_cmd_past_{};
    Vec3 wd_body_;
    Vec3 wd_global_;
    Vec3 dd_pcd_, d_wd_body_;
    double dt_;
    Vec34 pos_feet_global_goal_, vel_feet_global_goal_;
    


    // Control Parameters
    // double gait_height_;
    Vec3 pos_error_, vel_error_;
    Mat3 Kpp, Kdp, Kpw, Kdw;
    Mat3 Kp_swing_, Kd_swing_;
    // Mat3 Kp_swing_, Kd_swing_;
    

    // Limits
    Vec2 v_x_limit_, v_y_limit_, w_yaw_limit_;
    float _xMax, _xMin;
    float _yMax, _yMin;
    float _zMax, _zMin;
    float _rollMax, _rollMin;  // 滚动角 绕x轴旋转
    float _pitchMax, _pitchMin; // 俯仰角 绕y轴旋转
    float _yawMax, _yawMin; // 偏航角 绕z轴旋转

    // 轨迹
    void calcTrajectory(Vec34 desired_force_feet_global); // 计算轨迹
    Eigen::VectorXd Xt_;
    // Eigen::VectorXd Ut_;
    Eigen::MatrixXd Xd_;
    Eigen::MatrixXd Ud_;


    // double target_pos_[12] = {
    //     0.00571868, 0.608813, -1.21763, // -1.21763
    //     -0.00571868, 0.608813, -1.21763,
    //     0.00571868, 0.608813, -1.21763,
    //     -0.00571868, 0.608813, -1.21763
    // };
    double target_pos_FL[3] = {
        0.00571868, 1.29, -2.6
    };
    double target_pos_RR[3] = {
        -0.00571868, 0.84, -2.6
    };

    double start_pos_FL[3] = {};
    double start_pos_RR[3] = {};
    rclcpp::Time start_time_;

    double duration_ = 600; // steps
    double percent_ = 0; //%
    double phase = 0.0;
};

#endif // PASSIVEBALANCETEST_H