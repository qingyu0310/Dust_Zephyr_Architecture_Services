/**
 * @file imu.cpp
 * @author qingyu
 * @brief IMU 数据源管理、加热控制与姿态发布
 * @version 0.4
 * @date 2026-11-25
 */

#include "imu.hpp"
#include "heater.hpp"
#include <cmath>
#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include "log.hpp"

#pragma message "Compiling Modules/Imu/Drivers/Imu"

namespace imu {

/**
 * @brief 初始化 IMU 管理器
 *
 * 按依赖顺序串联各子模块：
 * 选择数据源 → 初始化驱动 → 初始化加热器
 * → 可选自动校准（AutoCalib）或辨识（AutoIdent）
 * → LateInit：flash 有校准数据则加载，无则保持 reg 默认
 * → 初始化姿态解算器。
 *
 * 校准数据优先级：
 * - AutoCalib 模式：在线采集 → 计算 offset → 写入 flash
 * - Normal 模式：不跑 Calibrate，由 LateInit 决定是否从 flash 加载
 * - 既无 flash 数据也未跑 Calibrate：使用 reg 出厂默认值
 *
 * @param mode ImuStartMode::Normal / AutoCalib / AutoIdent
 */
bool ImuManager::Init(ImuStartMode mode, const ImuOffsetData& offset, const alg::attitude::QuaternionEkf::Config& ekf, const heater::Config& heater)
{
    ready_ = false;

    if (!InitSource()) {
        DUST_LOG_ERR("InitSource failed");
        return false;
    }
    DUST_LOG_INF("InitSource done");

    // 用户区传入的静态零偏，前端内部深拷贝
    offset_ = offset;

    if (!heater_.Init(heater)) {
        DUST_LOG_ERR("heater init failed");
        return false;
    }

    if (mode == ImuStartMode::AutoCalib)
    {
        DUST_LOG_WRN("auto calib in 3s, keep the board still");
        k_msleep(3000);

        if (!Calibrate()) {
            DUST_LOG_ERR("calibrate failed");
            return false;
        }
        DUST_LOG_INF("calibrate done");
    }

    attitude_.Init(ekf);

    ready_ = true;
    DUST_LOG_INF("imu ready");
    
    return true;
}

/**
 * @brief 任务函数 — 单拍：读一帧 → 控温 → 姿态解算
 *
 * 循环、停止检查与 1ms 节拍由 Thread 外壳负责。
 *
 * @param context ImuManager 实例
 * @return Continue=正常；Retry=读取失败
 */
TaskResult ImuManager::Task(void* context)
{
    auto* self = static_cast<ImuManager*>(context);

    const auto kMeasureDT = [&]() -> float
    {
        static uint32_t last_cycle = 0;
        const uint32_t now_cycle = k_cycle_get_32();
        if (last_cycle == 0) {
            last_cycle = now_cycle;
            return self->sample_.dt;
        }
        const uint64_t delta_ns = k_cyc_to_ns_floor64(now_cycle - last_cycle);
        last_cycle = now_cycle;
        return (delta_ns == 0) ? self->sample_.dt : static_cast<float>(delta_ns) * 1.0e-9f;
    };

    if (!self->ReadSample(self->sample_)) {
        return TaskResult::Retry;
    }

    self->fail_count_ = 0;      // 连续失败计数：本拍读成功即清零

    // 采样时刻：本拍读取动作发生的 MCU 本地时刻
    self->pub_.sample_us = static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));

    // 用真实经过时间修正当前样本积分周期，避免调度抖动直接传进 EKF。
    self->sample_.dt = kMeasureDT();
    self->heater_.Update(self->sample_.temp);
    self->attitude_.Process(self->sample_, self->pub_);
    self->pub_.version++;
	
    zbus_chan_pub(&pub_imu_to, &self->pub_, K_MSEC(1));

    if (self->hook_ != nullptr) {
        self->hook_();
    }

    return TaskResult::Continue;
}

/**
 * @brief Retry 钩子：读失败后清零发布数据，按节流打日志
 *
 * 读失败是姿态链路的常态（偶发总线抖动），必须恒返回 true，
 * 不能让默认处置把整机杀掉。日志每 100 次一条，避免 1kHz 采样下刷屏。
 *
 * @param context ImuManager 实例
 * @return true=重进任务
 */
bool ImuManager::OnRetry(void* context)
{
    auto* self = static_cast<ImuManager*>(context);

    self->fail_count_++;
    self->pub_ = {};

    if (self->fail_count_ % 100 == 1) {
        DUST_LOG_ERR("imu read fail x%u", (unsigned)self->fail_count_);
    }

    return true;
}

/**
 * @brief 亡语：线程被处决前关掉加热 PWM 并清零发布数据
 *
 * 姿态线程自己不会主动退出，本钩子只在被 Halt 或 thread exit 杀掉时执行。
 *
 * @param context ImuManager 实例
 */
void ImuManager::OnExit(void* context)
{
    auto* self = static_cast<ImuManager*>(context);

    self->heater_.Off();
    self->pub_ = {};
}

/**
 * @brief 读取一帧后端物理量并应用前端零偏/比例校准
 */
bool ImuManager::ReadSample(Sample& sample)
{
    if (source_ == nullptr) {
        return false;
    }

    imu_dev::PhysicalSample phys {};
    if (!source_->Read(phys)) {
        return false;
    }

    for (uint8_t axis = 0; axis < 3; ++axis) {
        sample.accel[axis] = (phys.accel[axis] - offset_.accel_offset[axis]) * scale_.accel_scale[axis];
        sample.gyro[axis]  = (phys.gyro[axis]  - offset_.gyro_offset[axis])  * scale_.gyro_scale[axis];
    }
    sample.temp = phys.temp;
    sample.dt   = 0.001f;
    return true;
}

/**
 * @brief 静态零偏自动校准（仅更新内存 offset_，暂不读写 Flash）
 */
bool ImuManager::Calibrate()
{
    if (source_ == nullptr) {
        return false;
    }

    constexpr uint32_t kCalibPeriodUs = 1000;
    constexpr uint32_t kCalibCnt      = 200;
    constexpr float    kGravity       = 9.807f;
    constexpr uint32_t kSettleMs      = 50;

    k_busy_wait(kSettleMs * 1000);

    float gyro_sum[3]  = {0.0f, 0.0f, 0.0f};
    float accel_sum[3] = {0.0f, 0.0f, 0.0f};

    for (uint16_t sample_idx = 0; sample_idx < kCalibCnt; ++sample_idx) {
        imu_dev::PhysicalSample phys {};
        if (!source_->Read(phys)) {
            return false;
        }

        for (uint8_t axis = 0; axis < 3; ++axis) {
            gyro_sum[axis]  += phys.gyro[axis];
            accel_sum[axis] += phys.accel[axis];
        }

        k_busy_wait(kCalibPeriodUs);
    }

    const float inv_samples = 1.0f / static_cast<float>(kCalibCnt);
    float accel_mean[3] = {0.0f, 0.0f, 0.0f};
    float accel_norm_sq = 0.0f;

    for (uint8_t axis = 0; axis < 3; ++axis) {
        offset_.gyro_offset[axis] = gyro_sum[axis]  * inv_samples;
        accel_mean[axis]          = accel_sum[axis] * inv_samples;
        accel_norm_sq            += accel_mean[axis] * accel_mean[axis];
    }

    if (accel_norm_sq > 0.0f) {
        const float accel_norm    = std::sqrt(accel_norm_sq);
        const float gravity_scale = kGravity / accel_norm;

        for (uint8_t axis = 0; axis < 3; ++axis) {
            const float expected_gravity = accel_mean[axis] * gravity_scale;
            offset_.accel_offset[axis]   = accel_mean[axis] - expected_gravity;
        }
    }

    DUST_LOG_INF("calib gyro_off: %.6f %.6f %.6f",  (double)offset_.gyro_offset[0],  (double)offset_.gyro_offset[1],  (double)offset_.gyro_offset[2]);
    DUST_LOG_INF("calib accel_off: %.6f %.6f %.6f", (double)offset_.accel_offset[0], (double)offset_.accel_offset[1], (double)offset_.accel_offset[2]);

    return true;
}

/**
 * @brief 初始化外部注入的后端 IMU 数据源
 *
 * @return 是否成功初始化数据源
 */
bool ImuManager::InitSource()
{
    if (source_ == nullptr) {
        DUST_LOG_ERR("imu source not set");
        return false;
    }

    return source_->Init();
}

} // namespace imu
