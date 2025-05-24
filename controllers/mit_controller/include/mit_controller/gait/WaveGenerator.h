//
// Created by biao on 24-9-18.
//


#ifndef WAVEGENERATOR_H
#define WAVEGENERATOR_H
#include <chrono>
#include <mit_controller/common/enumClass.h>
#include <mit_controller/common/mathTypes.h>

// 定义一个内联函数，用于获取系统时间
inline long long getSystemTime() {
    // 获取当前时间
    const auto now = std::chrono::system_clock::now();
    // 获取当前时间与系统时间的差值
    const auto duration = now.time_since_epoch();
    // 将差值转换为微秒并返回
    return std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
}

class WaveGenerator {
public:
    /**
     * @param period 步态周期P
     * @param st_ratio 触地系数r
     * @param bias 偏移时间b与步态周期P的比值
     */
    WaveGenerator(double period, double st_ratio, const Vec4 &bias);

    ~WaveGenerator() = default;

    void update();

    [[nodiscard]] double get_t_stance() const { return period_ * st_ratio_; } // 返回设定的足端的触底时长
    [[nodiscard]] double get_t_swing() const { return period_ * (1 - st_ratio_); } // 返回设定的足端的离地时长
    [[nodiscard]] double get_t() const { return period_; } // 返回设定的步态周期

    Vec4 phase_;                // foot phase 足端相位
    VecInt4 contact_;           // foot contact 接触状态 0-腾空 ，1-触地
    Eigen::MatrixXd calFSMContacts(double dt_, int Horizon_, const WaveStatus status); // 计算接触状态矩阵
    
    WaveStatus status_{};       // Wave Status 

private:
    /**
     * Update phase, contact and status based on current time.
     * @param phase foot phase
     * @param contact foot contact
     * @param status Wave Status
     */
    void calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status);

    double period_{};
    double st_ratio_{}; // stance phase ratio
    Vec4 bias_;

    Vec4 normal_t_; // normalize time [0,1)
    Vec4 phase_past_; // foot phase
    VecInt4 contact_past_; // foot contact
    VecInt4 switch_status_;
    WaveStatus status_past_;

    long start_t_{};
};


#endif //WAVEGENERATOR_H
