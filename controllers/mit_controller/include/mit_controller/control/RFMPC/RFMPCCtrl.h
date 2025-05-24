#ifndef RFMPCCTRL_H
#define RFMPCCTRL_H

#include <memory>

#include "mit_controller/common/mathTypes.h"
#include <tuple>

class QuadrupedRobot;


class RFMPCCtrl
{
public:
    explicit RFMPCCtrl(const std::shared_ptr<QuadrupedRobot>& robot, Eigen::VectorXd Q_factors_, Eigen::VectorXd Qf_factors_, Eigen::VectorXd R_factors_);

    ~RFMPCCtrl() = default;
    /**
     * Calculate the desired feet end force
     * @param ddPcd desired body acceleration
     * @param dWbd desired body angular acceleration
     * @param rot_matrix current body rotation matrix
     * @param feet_pos_2_body feet positions to body under world frame
     * @param contact feet contact, 1 for contact, 0 for no contact
     * @return
     */

     Vec34 calF(const Eigen::VectorXd &Xt_, const Eigen::MatrixXd &Xd_, const Eigen::MatrixXd &Ud_, const double &dt);
    
     int getHorizon() {return Horizon_;}
    
private:

    void get_ABD_eta(const Eigen::VectorXd &Xt_, Vec12 &Ut_);

    // 计算常数矩阵 Cx_x, Cx_v, Cv_v, Cv_u, Cv_c
    std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Matrix3d, Eigen::MatrixXd, Eigen::Vector3d> eta_co_xv(Eigen::VectorXd fop);

    // 计算常数矩阵 CE_eta, CE_w, CE_c
    std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Vector3d> eta_co_R(Eigen::Matrix3d Rop, Eigen::Vector3d wop);
    
    // 计算常数矩阵 Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c
    std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Matrix3d, Eigen::MatrixXd, Eigen::Vector3d> eta_co_w(Eigen::Vector3d xop, 
        Eigen::Matrix3d Rop, Eigen::Vector3d wop, Eigen::VectorXd fop, Eigen::MatrixXd pf);

    void get_QP_sparse_form_eta(const Eigen::VectorXd &Xt_, Vec12 &Ut_, const Eigen::MatrixXd &Xd_, const Eigen::MatrixXd &Ud_);

    void solveQP();

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> H_qpoases;
    Eigen::VectorXd fT_qpoases;
    Eigen::Matrix<double, 12, 12> Q_;
    Eigen::Matrix<double, 12, 12> Qf_;
    Eigen::Matrix<double, 12, 12> R_;

    Mat3 Ib_;
    // Vec6 bd_;
    Vec3 g_, pcb_;
    double dt_;
    Vec12 F_, F_prev_;
    double mass_, decayRate_, mu_;
    Eigen::MatrixXd H, Aeq_, Aineq_; // QP矩阵, QP约束矩阵
    Eigen::VectorXd f, beq_, bineq_; // QP向量, QP约束向量

    Eigen::Matrix<double, 6, 3> friction_mat_; // 摩擦系数矩阵

    const int Horizon_ = 20; // MPC窗口大小
    Eigen::Matrix<double, 12, 12> Ad_; // 单刚体离散动力学Ad矩阵
    Eigen::Matrix<double, 12, 12> Bd_; // 单刚体离散动力学Bd矩阵
    Eigen::Matrix<double, 12, 1> d_;

    Eigen::Matrix<double, 9, 3> N_;
    Eigen::Matrix<double, 3, 9> invN_;

};

#endif // RFMPCCTRL_H