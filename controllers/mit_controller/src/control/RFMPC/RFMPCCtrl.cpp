#include "mit_controller/control/RFMPC/RFMPCCtrl.h"

#include <mit_controller/common/mathTools.h>
#include <mit_controller/robot/QuadrupedRobot.h>
#include <unsupported/Eigen/MatrixFunctions>

// #include "quadProgpp/QuadProg++.hh"
// #include <qpOASES.hpp>
// using namespace qpOASES;
#include "qpSWIFT.h"
#include "rclcpp/logging.hpp"

RFMPCCtrl::RFMPCCtrl(const std::shared_ptr<QuadrupedRobot>& robot, Eigen::VectorXd Q_factors_, Eigen::VectorXd Qf_factors_, Eigen::VectorXd R_factors_)
{
    // if (!robot) {
    //     RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Received null pointer for robot!");
    //     throw std::invalid_argument("Null pointer for robot");
    // }
    // else
    // {
    //     // 输出机器人质量
    //     RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "robot Success! Robot mass: %.2f", robot->mass_);
    // }
    mass_ = robot->mass_;  // 机器人质量

    
    decayRate_ = 1.0;
    g_ << 0, 0, -9.81;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set gravity vector g_");

    pcb_ = Vec3(0.0, 0.0, 0.0);
    Ib_ = Vec3(0.0792, 0.2085, 0.2265).asDiagonal();  // Go2机器人惯性矩阵
    mu_ = 0.3;  // 摩擦系数mu
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set inertia matrix Ib_");
    // dt_ = dt;

    // 注意，这些矩阵如果没有规定大小，必须初始化：N_.resize(6, 3);
    N_ << 0,0,0,
        0,0,1,
        0,-1,0,
        0,0,-1,
        0,0,0,
        1,0,0,
        0,1,0,
        -1,0,0,
        0,0,0; // N矩阵
    invN_ = N_.completeOrthogonalDecomposition().pseudoInverse();

    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set N_ matrix");

    friction_mat_ << 1, 0, -mu_,
                    -1, 0, -mu_, 
                    0, 1, -mu_, 
                    0, -1, -mu_, 
                    0, 0, 1, 
                    0, 0, -1;  // 摩擦系数矩阵
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set friction matrix");
    
    // R_.setZero();
    // // Vec3 ri_(0.1, 0.18, 0.08); // create a vector
    // Vec3 ri_(0.5, 0.5, 1.0); // create a vector
    // for (int i = 0; i < 4; i++)
    // {
    //     R_.block<3, 3>(i * 3, i * 3) = ri_.asDiagonal();
    // }
    // // std::stringstream R_ss;
    // // R_ss << R_;
    
    // // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "R_: \n%s", R_ss.str().c_str());
    // // std::exit(0);

    // Eigen::VectorXd Qi_(12); 
    // Eigen::VectorXd Qfi_(12); 
    // // Qi_ << 1e4, 1e4, 1e2, 1.0, 1.0, 100.0, 2e3, 1e3, 800.0, 100.0, 40.0, 10.0;
    // // Qfi_ << 1e4, 1.5e4, 2e2, 1.5, 1.0, 100.0, 2e3, 2e3, 800.0, 100.0, 60.0, 10.0;

    // Qi_ << 10.0, 10.0, 10.0, 2.0, 2.0, 10.0, 8.0, 8.0, 10.0, 4.0, 4.0, 10.0;
    // Qfi_ << 10.0, 10.0, 10.0, 2.0, 2.0, 10.0, 8.0, 8.0, 10.0, 4.0, 4.0, 10.0;


    Q_.setZero();
    Qf_.setZero();
    R_.setZero();
    Q_ = Q_factors_.asDiagonal();
    Qf_ = Qf_factors_.asDiagonal();
    R_ = R_factors_.asDiagonal();

    // int contactLegNum = 4; // 假设四条腿都接触地面
    // Vec3 F_support;
    // F_support << 0.0, 0.0, mass_ * 9.81 / contactLegNum; // 支撑力
    // for (int i(0); i < 4; ++i)
    // {
    //     F_prev_.block<3, 1>(i * 3, 0) = F_support;
    // }
    F_prev_.setZero();

    // 初始化F_prev_矩阵
    // int contactLegNum = 0;
    // for (int i(0); i < 4; ++i)
    // {
    //     if (contact[i] == 1)
    //     {
    //     contactLegNum += 1;
    //     }
    // }
    // Vec3 F_support;
    // F_support << (0.0, 0.0, mass_ * 9.81 / contactLegNum); // 支撑力

    // for (int i(0); i < 4; ++i)
    // {
    //     if (contact[i] == 1)
    //     { 
    //         F_prev_.block<3, 1>(i * 3, 0) = F_support;
    //     }
    //     else
    //     {  
    //         F_prev_.block<3, 1>(i * 3, 0) << 0, 0, 0;
    //     }
    // }

}

Vec34 RFMPCCtrl::calF(const Eigen::VectorXd &Xt_, const Eigen::MatrixXd &Xd_, const Eigen::MatrixXd &Ud_, const double &dt)
{

    dt_ = dt;
    get_QP_sparse_form_eta(Xt_, F_prev_, Xd_, Ud_); // 获取QP稀疏形式

    // std::stringstream Xd_ss, Ud_ss;
    // Xd_ss << Xd_;
    // Ud_ss << Ud_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Xd_: \n%s", Xd_ss.str().c_str());
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ud_: \n%s", Ud_ss.str().c_str());


    solveQP();  //  求解二次规划问题

    F_prev_ = F_; // 保存上一次的F

    // std::stringstream ss;
    // ss << F_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "F_: \n%s", ss.str().c_str());
    return vec12ToVec34(F_);
}

void RFMPCCtrl::get_QP_sparse_form_eta(const Eigen::VectorXd &Xt_, Vec12 &Ut_, const Eigen::MatrixXd &Xd_, const Eigen::MatrixXd &Ud_)
{
    int nX = 12;
    int nU = 12;

    Eigen::Matrix3d Qx = Q_.block<3, 3>(0, 0);
    Eigen::Matrix3d Qv = Q_.block<3, 3>(3, 3);
    Eigen::Matrix3d Qeta = Q_.block<3, 3>(6, 6);
    Eigen::Matrix3d Qw = Q_.block<3, 3>(9, 9);

    Eigen::Matrix3d Qxf = Qf_.block<3, 3>(0, 0);
    Eigen::Matrix3d Qvf = Qf_.block<3, 3>(3, 3);
    Eigen::Matrix3d Qetaf = Qf_.block<3, 3>(6, 6);
    Eigen::Matrix3d Qwf = Qf_.block<3, 3>(9, 9);

    Eigen::Matrix3d Rt_ = Eigen::Map<const Eigen::Matrix3d>(Xt_.segment(6, 9).data());
    Eigen::VectorXd qt_(12);
    qt_ << Xt_.segment<3>(0), 
           Xt_.segment<3>(3), 
            0,
            0,
            0,
            Xt_.segment<3>(15);

    get_ABD_eta(Xt_, Ut_); // 获取Ad_,Bd_,b_矩阵

    // lb <= Fz <= ub
    Eigen::MatrixXd Fzd_ = Eigen::MatrixXd::Zero(4, Horizon_);
    Fzd_.row(0) = Ud_.row(2);
    Fzd_.row(1) = Ud_.row(5);
    Fzd_.row(2) = Ud_.row(8);
    Fzd_.row(3) = Ud_.row(11);
    Eigen::MatrixXd lb_ = Eigen::MatrixXd::Zero(4, Horizon_);
    lb_ = Fzd_ * (-1.0);
    Eigen::MatrixXd ub_ = Eigen::MatrixXd::Zero(4, Horizon_);
    ub_ = Fzd_ * (2.0);

    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set lb_ ub_");

    // 初始化 H, f, Aineq, bineq, Aeq, beq
    H = Eigen::MatrixXd::Zero((nX + nU) * Horizon_, (nX + nU) * Horizon_);
    f = Eigen::VectorXd::Zero(H.rows());
    Aeq_ = Eigen::MatrixXd::Zero(nX * Horizon_, (nX + nU) * Horizon_);
    beq_ = Eigen::VectorXd::Zero(Aeq_.rows());
    
    int nAineq_unit = friction_mat_.rows();
    Aineq_ = Eigen::MatrixXd::Zero(4 * nAineq_unit * Horizon_, (nX + nU) * Horizon_);
    bineq_ = Eigen::VectorXd::Zero(Aineq_.rows());

    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Aeq_ beq_ Aineq_ bineq_");

    for (int i_hor = 0; i_hor < Horizon_; i_hor++)
    {
        Eigen::Vector3d xd = Xd_.block<3, 1>(0, i_hor);
        Eigen::Vector3d vd = Xd_.block<3, 1>(3, i_hor);
        // Eigen::Matrix3d Rd = Xd_.block<3, 3>(6, i_hor);
        // Eigen::Matrix3d Rd = Eigen::Map<Eigen::Matrix3d>(Xd_.block<9, 1>(6, i_hor).data());
        Eigen::Matrix3d Rd = Eigen::Map<const Eigen::Matrix3d>(Xd_.block<9, 1>(6, i_hor).data());
        // Eigen::Matrix3d Rt_ = Eigen::Map<const Eigen::Matrix3d>(Xt_.segment(6, 9).data());
        Eigen::Vector3d wd = Xd_.block<3, 1>(15, i_hor);

        
        // std::stringstream xdss, vdss, Rdss, wdss;
        // xdss << xd;
        // vdss << vd;
        // Rdss << Rd;
        // wdss << wd;
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "xd: %s, vd: %s, Rd: %s, wd: %s", xdss.str().c_str(), vdss.str().c_str(), Rdss.str().c_str(), wdss.str().c_str());

        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set xd vd Rd wd");

        // Objective function
        size_t idx_u = i_hor * (nX + nU);
        size_t idx_x = i_hor * (nX + nU) + nU;
        if (i_hor == Horizon_ - 1)
        {
            H.block<12, 12>(idx_x, idx_x) = Qf_ *  std::pow(decayRate_, i_hor);
            f.segment(idx_x,3) = -Qxf * xd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 3,3) = -Qvf * vd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 6,3) = Qetaf * Log(Rd.transpose() * Rt_) * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 9,3) = -Qwf * wd * std::pow(decayRate_, i_hor);
            // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set H1 f1");
        }
        else
        {
            H.block<12, 12>(idx_x, idx_x) = Q_ * std::pow(decayRate_, i_hor);
            f.segment(idx_x,3) = -Qx * xd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 3,3) = -Qv * vd * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 6,3) = Qeta * Log(Rd.transpose() * Rt_) * std::pow(decayRate_, i_hor);
            f.segment(idx_x + 9,3) = -Qw * wd * std::pow(decayRate_, i_hor);
            // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set H2 f2");
        }
        H.block<12, 12>(idx_u, idx_u) = R_ * std::pow(decayRate_, i_hor);
        f.segment(idx_u, 12) = R_.transpose() * (Ut_-Ud_.col(i_hor)) * std::pow(decayRate_, i_hor);
        
        // std::stringstream Rd_ss,Rt_ss,RdRt_ss;
        // Rd_ss << Rd;
        // Rt_ss << Rt_;
        // RdRt_ss << Qeta * Log(Rd.transpose() * Rt_);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Rd: %s, Rt: %s, RdRt: %s", Rd_ss.str().c_str(), Rt_ss.str().c_str(), RdRt_ss.str().c_str());
        
        // std::stringstream R_ss, Ut_ss, Ud_ss;
        // R_ss << R_;
        // Ut_ss << Ut_;
        // Ud_ss << Ud_.col(i_hor);
        
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "R: %s, Ut: %s, Ud: %s", R_ss.str().c_str(), Ut_ss.str().c_str(), Ud_ss.str().c_str());

        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set H3 f3");
    
        // Equality constraints
        if (i_hor == 0)
        {
            Aeq_.block<12, 24>(0, 0) << -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            beq_.segment<12>(0) << Ad_ * qt_ + d_;
            // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Aeq beq 1");
        }
        else
        {
            Aeq_.block<12, 36>(i_hor * 12, (i_hor - 1) * 24 + 12) << -Ad_, -Bd_, Eigen::MatrixXd::Identity(nX, nX);
            beq_.segment<12>(i_hor * 12) <<  d_;
            // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Aeq beq 2");
        }

        // Inequality constraints
        Eigen::MatrixXd Fi = Eigen::MatrixXd::Zero(4 * nAineq_unit, 12);
        Eigen::VectorXd hi = Eigen::VectorXd::Zero(Fi.rows());
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Fi hi 0");

        for (size_t i_leg = 0; i_leg < 4; i_leg++)
        {
            size_t idx_F = i_leg * nAineq_unit;
            size_t idx_h = i_leg * 3;
            Fi.block(idx_F, idx_h, nAineq_unit, 3) = friction_mat_;
            Eigen::VectorXd friction_vec_(6);
            friction_vec_ << mu_*Ut_(idx_h + 2)- Ut_(idx_h),
                             mu_*Ut_(idx_h + 2)+ Ut_(idx_h),
                             mu_*Ut_(idx_h + 2)- Ut_(idx_h + 1),
                             mu_*Ut_(idx_h + 2)+ Ut_(idx_h + 1),
                             ub_(i_leg, i_hor) - Ut_(idx_h + 2) + Ud_(idx_h + 2, i_hor),
                             -lb_(i_leg, i_hor) + Ut_(idx_h + 2) - Ud_(idx_h + 2, i_hor);
            hi.segment(idx_F, friction_vec_.size()) = friction_vec_;
            // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Fi hi");
        }
        int idx_A = i_hor * 4 * nAineq_unit;
        int idx_z = i_hor * (nX + nU);
        Aineq_.block(idx_A, idx_z, Fi.rows(), Fi.cols()) = Fi;
        bineq_.segment(idx_A, hi.size()) = hi;
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set Aineq bineq 1");

    }

    // 调试，输出H, f, Aeq_, beq_, Aineq_, bineq_
    // std::stringstream Hss, fss, Aeqss, beqss, Aineqss, bineqss;
    // Hss << H;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "H: \n%s", Hss.str().c_str());
    // fss << f;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "f: \n%s", fss.str().c_str());
    // Aeqss << Aeq_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Aeq_: \n%s", Aeqss.str().c_str());
    // beqss << beq_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "beq_: \n%s", beqss.str().c_str());
    // Aineqss << Aineq_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Aineq_: \n%s", Aineqss.str().c_str());
    // bineqss << bineq_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "bineq_: \n%s", bineqss.str().c_str());
    // std::exit(0);

}

void RFMPCCtrl::get_ABD_eta(const Eigen::VectorXd &Xt_, Vec12 &Ut_)
{
    // 提取位置向量 (索引 0–2)
    Vec3 xop = Xt_.segment<3>(0);
    // 提取速度向量 (索引 3–5)
    // Vec3 vop = Xt_.segment<3>(3);
    // 提取旋转矩阵 (索引 6–14)，映射为 3x3 矩阵
    RotMat Rop = Eigen::Map<const Eigen::Matrix3d>(Xt_.segment(6, 9).data());
    // 提取角速度向量 (索引 15–17)
    Vec3 wop = Xt_.segment<3>(15);
    // 提取4个三维向量 (索引 18–29)
    Vec34 pf34 = Eigen::Map<const Vec34>(Xt_.segment(18, 12).data(), 3, 4);
    // std::stringstream pf34_ss;
    // pf34_ss << pf34;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "pf34: \n%s", pf34_ss.str().c_str());

    // Getting constants for linear matrices
    auto [Cx_x, Cx_v, Cv_v, Cv_u, Cv_c] = eta_co_xv(Ut_);
    auto [CE_eta, CE_w, CE_c] = eta_co_R(Rop, wop);
    auto [Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c] = eta_co_w(xop, Rop, wop, Ut_, pf34);
    
    // Assemble matrices Ad_, Bd_, d_
    Ad_ <<  Cx_x, Cx_v, Eigen::MatrixXd::Zero(3, 6),
            Eigen::MatrixXd::Zero(3, 3), Cv_v, Eigen::MatrixXd::Zero(3, 6),
            Eigen::MatrixXd::Zero(3, 6), CE_eta, CE_w,
            Cw_x, Eigen::MatrixXd::Zero(3, 3), Cw_eta, Cw_w;

    Bd_ << Eigen::MatrixXd::Zero(3, 12),
         Cv_u,
         Eigen::MatrixXd::Zero(3, 12),
         Cw_u;

    d_ << Eigen::MatrixXd::Zero(3, 1),
         Cv_c,
         CE_c,
         Cw_c;
    
    
    // 调试，输出Ad_, Bd_, d_
    // std::stringstream Ass,Bss,dss;
    // Ass << Ad_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ad_: \n%s", Ass.str().c_str());
    // Bss << Bd_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Bd_: \n%s", Bss.str().c_str());
    // dss << d_;
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "d_: \n%s", dss.str().c_str());
    // std::exit(0);
}

// eta_co_xv function
std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Matrix3d, Eigen::MatrixXd, Eigen::Vector3d> RFMPCCtrl::eta_co_xv(Eigen::VectorXd fop)
{
    Eigen::Matrix3d Cx_x = I3;
    Eigen::Matrix3d Cx_v = I3 * dt_;

    Eigen::Matrix3d Cv_v = I3;
    Eigen::MatrixXd Eye4(3,12);
    Eye4 << I3, I3, I3, I3;
    Eigen::MatrixXd Cv_u(3,12);
    Cv_u.setZero();
    Cv_u = dt_ / mass_ * Eye4;
    Eigen::Vector3d Cv_c = Cv_u * fop + g_ * dt_;

    return std::make_tuple(Cx_x, Cx_v, Cv_v, Cv_u, Cv_c);
}

// eta_co_R function
std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Vector3d> RFMPCCtrl::eta_co_R(Eigen::Matrix3d Rop, Eigen::Vector3d wop) {
    
    // 计算矩阵N的伪逆矩阵
    // Eigen::Matrix<double, 3, 9> invN = N_.completeOrthogonalDecomposition().pseudoInverse(); // 求解N * X = I3的X
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Set gravity vector invN");

    Eigen::Matrix<double, 9, 3> C_eta = kron(I3, Rop * skew(wop)) * N_ + kron(I3, Rop) * N_skew(wop);
    Eigen::Matrix<double, 9, 3> C_w = kron(I3, Rop) * N_;
    Eigen::Matrix<double, 9, 1> C_c = vec(Rop*skew(wop)) - kron(I3, Rop) * N_ * wop;

    Eigen::Matrix3d CE_eta, CE_w;
    CE_eta.setZero();
    CE_w.setZero();
    CE_eta = I3 + invN_ * dt_ * kron(I3, Rop.transpose()) * C_eta; 
    CE_w = invN_ * dt_ * kron(I3, Rop.transpose()) * C_w;  
    Eigen::Vector3d CE_c;
    CE_c.setZero();
    CE_c = invN_ * dt_ * kron(I3, Rop.transpose()) * C_c;   

    return std::make_tuple(CE_eta, CE_w, CE_c);
}

// eta_co_w function
std::tuple<Eigen::Matrix3d, Eigen::Matrix3d, Eigen::Matrix3d, Eigen::MatrixXd, Eigen::Vector3d> RFMPCCtrl::eta_co_w(Eigen::Vector3d xop, 
    Eigen::Matrix3d Rop, Eigen::Vector3d wop, Eigen::VectorXd fop, Eigen::MatrixXd pf) {
   
    Vec3 r1 = pf.col(0) - xop;
    Vec3 r2 = pf.col(1) - xop;
    Vec3 r3 = pf.col(2) - xop;
    Vec3 r4 = pf.col(3) - xop;

    
    Eigen::MatrixXd hatr(3,12);
    Eigen::MatrixXd Eye4(3,12);
    Eye4 << I3, I3, I3, I3;
    hatr << skew(r1), skew(r2), skew(r3), skew(r4);
    Vec3 Mop = hatr * fop;

    Eigen::Matrix3d temp_J_w = skew(Ib_ * wop) - skew(wop) * Ib_;
    Eigen::Vector3d sum_fop = Eye4 * fop;

    Eigen::Matrix3d Cx = Rop.transpose() * skew(sum_fop);

    Eigen::Matrix3d Ceta = kron(I3, (Rop.transpose() * Mop).transpose()) * N_ - temp_J_w * skew(wop);
    Eigen::Matrix3d Cw = temp_J_w;
    Eigen::MatrixXd Cu(3,12);
    Cu.setZero();
    Cu = Rop.transpose() * hatr;
    Eigen::Vector3d Cc = -skew(wop) * Ib_ * wop + Rop.transpose() * Mop - temp_J_w * wop - Cx * xop;

    Eigen::Matrix3d inv_Ib_ = Ib_.inverse();

    Eigen::Matrix3d Cw_x =  dt_ * (inv_Ib_ * Cx);
    Eigen::Matrix3d Cw_eta = dt_ * (inv_Ib_ * Ceta);
    Eigen::Matrix3d Cw_w = dt_ * (inv_Ib_ * Cw) + I3;
    Eigen::MatrixXd Cw_u(3,12);
    Cw_u.setZero();
    Cw_u = dt_ * (inv_Ib_ * Cu);
    Eigen::Vector3d Cw_c = dt_ * (inv_Ib_ * Cc); 

    return std::make_tuple(Cw_x, Cw_eta, Cw_w, Cw_u, Cw_c);
}

void RFMPCCtrl::solveQP()
{

    // 设置 QP 问题
    /*
    min 0.5 * x^T * H * x + c^T * x
    s.t. A * x = b
         G * x <= h
    x = [du0,x1,du1,x2,...,duN-1,xN]
    */
    qp_real *P = H.data();
    qp_real *c = f.data();
    qp_real *A = Aeq_.data();
    qp_real *b = beq_.data();
    qp_real *G = Aineq_.data();
    qp_real *h = bineq_.data();


    qp_int n = H.cols(); // 状态和输入维数
    qp_int m_eq = Aeq_.rows(); // 等式约束的数量
    qp_int m_ineq = Aineq_.rows(); // 不等式约束的数量

    // 设置 QP 问题
    QP *myQP;

    myQP = QP_SETUP_dense(n, m_ineq, m_eq, P, A, G, c, h, b, NULL, COLUMN_MAJOR_ORDERING);
    /*!***************************************
	* 
	*	After this, you can change the solver settings like this
	*	myQP->options->maxit  = 30   (to change the maximum number of iterations to 30; default is 100)
	*	myQP->options->reltol = 1e-3 (to change the Relative tolerance to 1e-3; default is 1e-6)
	*	myQP->options->abstol  = 1e-3 (to change the Absolute tolerance to 1e-3; default is 1e-6)
	*	myQP->options->SIGMA  = 50 (to change the SIGMA to 50; default is 100; recommended not to change this)
	*	myQP->options->VERBOSE  = 0 (displays no output when set to 0; default is 1 which corresponds to complete verbose mode)
	*
	******************************************/

    // qp_int ExitCode = QP_SOLVE(myQP);
    QP_SOLVE(myQP);

    // if (myQP != NULL)
	// 	printf("Setup Time     : %f ms\n", myQP->stats_->tsetup * 1000.0);
	// if (ExitCode == QP_OPTIMAL)
	// {
	// 	printf("Solve Time     : %f ms\n", (myQP->stats_->tsolve + myQP->stats_->tsetup) * 1000.0);
	// 	printf("KKT_Solve Time : %f ms\n", myQP->stats_->kkt_time * 1000.0);
	// 	printf("LDL Time       : %f ms\n", myQP->stats_->ldl_numeric * 1000.0);
	// 	printf("Diff	       : %f ms\n", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	printf("Iterations     : %ld\n", myQP->stats_->IterationCount);
	// 	printf("Optimal Solution Found\n");
	// }
	// if (ExitCode == QP_MAXIT)
	// {
	// 	printf("Solve Time     : %f ms\n", myQP->stats_->tsolve * 1000.0);
	// 	printf("KKT_Solve Time : %f ms\n", myQP->stats_->kkt_time * 1000.0);
	// 	printf("LDL Time       : %f ms\n", myQP->stats_->ldl_numeric * 1000.0);
	// 	printf("Diff	       : %f ms\n", (myQP->stats_->kkt_time - myQP->stats_->ldl_numeric) * 1000.0);
	// 	printf("Iterations     : %ld\n", myQP->stats_->IterationCount);
	// 	printf("Maximum Iterations reached\n");
	// }

	// if (ExitCode == QP_FATAL)
	// {
	// 	printf("Unknown Error Detected\n");
	// }

	// if (ExitCode == QP_KKTFAIL)
	// {
	// 	printf("LDL Factorization fail\n");
	// }

	/*! The Solution can be found as real pointer in myQP->x;It is an array of Dimension n*/
	// std::cout << "Solution" << std::endl;

	// for (int i = 0; i < n; ++i)
	// {
	// 	std::cout << "x[" << i << "]: " << myQP->x[i] << std::endl;
	// }

    for (int i = 0; i < 12; ++i)
	{
		F_(i) = F_prev_(i) +  myQP->x[i] ;
	}

	QP_CLEANUP_dense(myQP);

}