//
// Created by biao on 24-9-18.
//

#include <utility>

#include "mit_controller/gait/WaveGenerator.h"

#include <iostream>

// 构造函数，初始化WaveGenerator对象
WaveGenerator::WaveGenerator(double period, double st_ratio, const Vec4 &bias) {

    // 初始化phase_past_为0.5
    phase_past_ << 0.5, 0.5, 0.5, 0.5;
    // 初始化contact_past_为0； 1-接触，0-离地
    contact_past_.setZero();
    // 初始化status_past_为SWING_ALL
    status_past_ = WaveStatus::SWING_ALL;
    // 初始化status_为SWING_ALL
    status_ = WaveStatus::SWING_ALL;

    // 初始化period_为period
    period_ = period;
    // 初始化st_ratio_为st_ratio
    st_ratio_ = st_ratio;
    // 初始化bias_为bias
    bias_ = bias;

    // 如果st_ratio_大于等于1或者小于等于0，则输出错误信息并退出程序
    if (st_ratio_ >= 1 || st_ratio_ <= 0) {
        std::cerr << "[ERROR] The stancePhaseRatio of WaveGenerator should between (0, 1)"
                << std::endl;
        exit(-1);
    }

    // 遍历bias_的每一行
    for (int i(0); i < bias_.rows(); i++) {
        // 如果bias_(i)大于1或者小于0，则输出错误信息并退出程序
        if (bias_(i) > 1 || bias_(i) < 0) {
            std::cerr << "[ERROR] The bias of WaveGenerator should between [0, 1]"
                    << std::endl;
            exit(-1);
        }
    }
    // 初始化start_t_为当前系统时间
    start_t_ = getSystemTime();
}

// 更新函数
auto WaveGenerator::update() -> void {
    // 计算波，根据status_初始化和更新phase_、contact_
    calcWave(phase_, contact_, status_);

    // 如果状态发生变化
    if (status_ != status_past_) {
        // 如果切换状态为0
        if (switch_status_.sum() == 0) {
            // 设置切换状态为1
            switch_status_.setOnes();
        }
        // 计算波，根据status_past_初始化和更新phase_past_、contact_past_
        calcWave(phase_past_, contact_past_, status_past_);

        // 如果状态为stance_all且之前为swing_all
        if (status_ == WaveStatus::STANCE_ALL && status_past_ == WaveStatus::SWING_ALL) {
            // 设置contact_past_为1
            contact_past_.setOnes();
        // 如果状态为swing_all且之前为stance_all
        } else if (status_ == WaveStatus::SWING_ALL && status_past_ == WaveStatus::STANCE_ALL) {
            // 设置contact_past_为0
            contact_past_.setZero();
        } else if (status_ == WaveStatus::STANCE_Passive_Diagonal){
            contact_past_ << 0, 1, 1, 0;
        }
    }

    // 如果发生了状态切换，则更新phase_和contact_
    if (switch_status_.sum() != 0) {
        // 遍历4个元素
        for (int i(0); i < 4; ++i) {
            // 如果contact_和contact_past_相等
            if (contact_(i) == contact_past_(i)) {
                // 设置switch_status_为0，状态不切换
                switch_status_(i) = 0;
            // 如果contact_和contact_past_不相等
            } else {
                // 设置contact_为contact_past_
                contact_(i) = contact_past_(i);
                // 设置phase_为phase_past_
                phase_(i) = phase_past_(i);
            }
        }
        // 如果状态切换完成
        if (switch_status_.sum() == 0) {
            // 设置status_past_为status_
            status_past_ = status_;
        }
    }
}

// 输入参数：相位、接触状态，波形
// 输出参数：相位、接触状态
void WaveGenerator::calcWave(Vec4 &phase, VecInt4 &contact, const WaveStatus status) {
    // 根据状态计算波形
    switch (status) {
        case WaveStatus::WAVE_ALL: {
            // 计算过去的时间，从波形初始化开始到现在的时间
            const double past_t = static_cast<double>(getSystemTime() - start_t_) * 1e-6;
            // 遍历四个波形
            for (int i(0); i < 4; ++i) {
                // 计算每个波形的正常时间，从0到1
                normal_t_(i) =
                        fmod(past_t + period_ - period_ * bias_(i), period_) / period_; // fmod(x,y)取x对y的余数
                // 判断波形是否接触
                if (normal_t_(i) < st_ratio_) {
                    contact(i) = 1;
                    phase(i) = normal_t_(i) / st_ratio_;
                } else {
                    contact(i) = 0;
                    phase(i) = (normal_t_(i) - st_ratio_) / (1 - st_ratio_);
                }
            }
            break;
        }
        case WaveStatus::SWING_ALL: {
            // 所有波形都处于摆动状态
            contact.setZero();
            phase << 0.5, 0.5, 0.5, 0.5;
            break;
        }
        case WaveStatus::STANCE_ALL: {
            // 所有波形都处于支撑状态
            contact.setOnes();
            phase << 0.5, 0.5, 0.5, 0.5;
            break;
        }
        case WaveStatus::STANCE_Passive_Diagonal: {
            // 对角线脚处于支撑状态
            contact << 0, 1, 1, 0;
            phase << 0.5, 0.5, 0.5, 0.5;
            break;
        }
    }
}

Eigen::MatrixXd WaveGenerator::calFSMContacts(double dt_, int Horizon_, const WaveStatus status) {
    Eigen::MatrixXd contact(4,Horizon_);
    contact.setZero();
    switch (status) {
        case WaveStatus::WAVE_ALL: {
            // 计算过去的时间，从波形初始化开始到现在的时间
            const double past_t = static_cast<double>(getSystemTime() - start_t_) * 1e-6;
            double predict_t = 0;
            Vec4 foot_t_;
            for (int i(0); i < Horizon_; i++) {
                predict_t = past_t + i * dt_;
                for (int j(0); j < 4; ++j) {
                    // 计算每个波形的正常时间，从0到1
                    foot_t_(j) =
                            fmod(predict_t + period_ - period_ * bias_(j), period_) / period_; // fmod(x,y)取x对y的余数
                    // 判断波形是否接触
                    if (foot_t_(j) < st_ratio_) {
                        contact(j, i) = 1;
                    } else {
                        contact(j, i) = 0;
                    }
                }
            }
            break;
        }
        case WaveStatus::SWING_ALL: {
            contact.setZero();
            break;
        }
        case WaveStatus::STANCE_ALL: {
            contact.setOnes();
            break;
        }
        case WaveStatus::STANCE_Passive_Diagonal: {
            for (int i(0); i < Horizon_; i++) {
                contact.col(i) << 0, 1, 1, 0;
            }
            break;
        }
    }
    return contact;
}
