/**
 * @file heater.cpp
 * @author qingyu
 * @brief 加热器 PWM 初始化、PID 控温与稳态判据
 * @version 0.3
 * @date 2026-10-23
 */

#include "heater.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/pwm.h>

#pragma message "Compiling Modules/Imu/Drivers/Heater"

namespace heater {

/**
 * @brief 初始化 PWM 加热器与 PID 控制器
 *
 * 从 devicetree 获取 IMU 加热 PWM 实例，
 * 初始化 PID 控制器并设置初始占空比为下限。
 *
 * @param cfg 加热器配置
 * @return true  初始化成功
 * @return false PWM 初始化失败
 */
bool Heater::Init(const Config& cfg)
{
    static const pwm_dt_spec heater_pwm = PWM_DT_SPEC_GET(DT_ALIAS(imu_pwm));
    if (!heater_pwm_.init(heater_pwm)) return false;

    cfg_ = cfg;
    pid_.Init(cfg_.pid);

    duty_ = cfg_.duty_min;
    initialized_ = true;

    return heater_pwm_.SetDuty(duty_);
}

/**
 * @brief 更新 PWM 占空比
 *
 * PID 闭环控温，输出限幅后写入 PWM。
 *
 * @param temperature 当前 IMU 温度 (°C)
 */
__attribute__((section(".isr")))
void Heater::Update(float temperature)
{
    if (!initialized_) return;

    duty_ = pid_.Calc(cfg_.target_temp, temperature);

    duty_ = std::clamp(duty_, cfg_.duty_min, cfg_.duty_max);
    (void)heater_pwm_.SetDuty(duty_);
}

/**
 * @brief 关闭加热输出
 *
 * 线程退出时调用：PID 积分与当前 duty 都清零，PWM 拉到 0。
 */
void Heater::Off()
{
    duty_ = cfg_.duty_min;
    pid_.Reset();
    (void)heater_pwm_.Stop();
}

} // namespace heater
