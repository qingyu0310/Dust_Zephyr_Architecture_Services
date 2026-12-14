/**
 * @file imu.hpp
 * @author qingyu
 * @brief IMU 模块公共接口与采样数据结构
 * @version 0.3
 * @date 2026-10-23
 */

#pragma once

#include <cstdint>
#include "imu_to.hpp"
#include "quaternion.hpp"
#include "thread.hpp"
#include "imu_types.hpp"
#include "heater.hpp"
#include "processor.hpp"

namespace imu {

enum class ImuStartMode : uint8_t
{
    Normal = 0,         // 正常模式
    AutoCalib,          // 自动校准，设置陀螺仪偏置
};

class ImuManager final
{
public:
    static constexpr k_timeout_t kPeriod = K_MSEC(1);   // 采集节拍

    /**
     * @brief 绑定后端 IMU 数据源（用户区显式注入时优先使用）
     * @param source 后端数据源指针
     */
    void SetSource(Source* source) { source_ = source; }

    /**
     * @brief 初始化 IMU 管理器
     * @param mode       启动模式
     * @param offset     静态零偏
     * @param ekf        EKF 配置
     * @param heater_cfg 加热 PID 配置
     * @return true=成功
     */
    bool Init(ImuStartMode mode, const ImuOffsetData& offset, const alg::attitude::QuaternionEkf::Config& ekf, const heater::Config& heater);

    bool Start(ThreadPrio prio = ThreadPrio::Normal)
    {
        if (!ready_) {
            return false;
        }
        // 姿态链路：读失败由 OnRetry 节流兜住，救命失败则全杀
        thread_.Start(TaskEntry, kPeriod, prio, this, "imu", { OnRetry, OnExit, ThreadFaultPolicy::Recover });
        return true;
    }

    bool ReadSample(Sample& sample);

    /**
     * @brief 本拍样本
     * @return 样本引用
     */
    const Sample& GetSample() const { return sample_; }

    /**
     * @brief 本拍已发布的消息
     * @return 消息引用
     */
    const topic::imu_to::Message& GetMessage() const { return pub_; }

    /**
     * @brief 加热器
     * @return Heater 引用
     */
    heater::Heater& Heater() { return heater_; }

    /**
     * @brief EKF 内部状态，供诊断
     * @return EKF 状态引用
     */
    const alg::attitude::QuaternionEkf::State& EkfState() const { return attitude_.EkfState(); }

    /**
     * @brief 每拍回调，由用户区设置
     *
     * 在 Task 末尾调用，用户区通过自己持有的实例访问本拍数据。
     */
    using Hook = void (*)();

    /**
     * @brief 设置每拍回调
     * @param hook 回调函数，nullptr=不调用
     */
    void SetHook(Hook hook) { hook_ = hook; }

    /**
     * @brief 暂停 / 恢复采集线程
     */
    void Pause()  { thread_.Pause(); }
    void Resume() { thread_.Resume(); }

private:
    Source                  *source_    = nullptr;
    Sample                  sample_     {};
    ImuOffsetData           offset_     {};
    ImuScaleData            scale_      {};
    attitude::Processor     attitude_   {};
    heater::Heater          heater_     {};

    topic::imu_to::Message  pub_        {};
    uint32_t                fail_count_ = 0;                        // 连续读失败次数（日志节流用）

    Hook                    hook_       = nullptr;                  // 每拍回调

    Thread<2048>            thread_     {};
    bool                    ready_      = false;

    bool InitSource();
	
    bool Calibrate();

    static bool OnRetry(void* context);     // Retry 钩子：读失败节流 + 清零发布数据
    static void OnExit(void* context);      // 亡语：关加热 PWM + 清零发布数据（被处决时）

    TaskResult Task(void* context);

    static TaskResult TaskEntry(void* context)
    {
        return static_cast<ImuManager*>(context)->Task(context);
    }
};


} // namespace imu
