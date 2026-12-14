/**
 * @file remote.cpp
 * @author qingyu
 * @brief 遥控器接收机服务 — 线程内协议解析
 * @version 0.7
 * @date 2026-12-14
 */

#include "remote.hpp"
#include "log.hpp"
#include <cstring>
#include <zephyr/kernel.h>

extern const remote::RemoteEntry __remote_start[];
extern const remote::RemoteEntry __remote_end[];

namespace remote {

/**
 * @brief 遥控器任务 — 单拍：收一次 UART 数据并送入解析器
 *
 * 循环、停止检查由 Thread 外壳负责；节拍由这里的 k_sem_take 决定：
 * 数据到达立即返回，无数据时最多等 kPollWait。
 *
 * @param context Remote 实例
 * @return Continue=正常；Retry=锁定后超时未收到有效帧（交给恢复钩子）
 */
TaskResult Remote::Task(void* context)
{
    auto* self = static_cast<Remote*>(context);

    if (k_sem_take(&self->uart_->sem_, kPollWait) == 0)
    {
        uint8_t tmp[32];
        while (true)
        {
            uint16_t n = self->uart_->Read(tmp, sizeof(tmp));
            if (n == 0) break;

            self->ProcessChunk(tmp, n);
            zbus_chan_pub(&pub_remote_to, &self->pub_, K_MSEC(1));

            if (self->hook_ != nullptr) {
                self->hook_();
            }
        }

        return TaskResult::Continue;
    }

    const uint32_t now = k_uptime_get_32();
    if (self->detect_.locked != nullptr && now - self->detect_.last_valid_ms >= kRemoteTimeoutMs)
    {
        return TaskResult::Retry;
    }

    return TaskResult::Continue;
}

/**
 * @brief Retry 钩子：遥控器失联后把发布数据清零并重进任务
 *
 * 只清一次（lost 置位作为标记），后续超时周期不再重复打日志与发布。
 *
 * @param context Remote 实例
 * @return true=重进任务
 */
bool Remote::OnRetry(void* context)
{
    auto* self = static_cast<Remote*>(context);

    if (!self->detect_.lost && self->detect_.locked != nullptr) {
        DUST_LOG_ERR("lost %s", self->detect_.locked->name);
        self->detect_.lost = true;
    }

    self->pub_ = {};
    zbus_chan_pub(&pub_remote_to, &self->pub_, K_MSEC(1));

    return true;
}

/**
 * @brief 亡语：线程被处决前清零发布数据
 *
 * 遥控线程自己不会主动退出，本钩子只在被 Halt 或 thread exit 杀掉时执行，
 * 避免下游继续拿到失联前的最后一帧。
 *
 * @param context Remote 实例
 */
void Remote::OnExit(void* context)
{
    auto* self = static_cast<Remote*>(context);

    self->pub_ = {};
    zbus_chan_pub(&pub_remote_to, &self->pub_, K_MSEC(1));
}

/**
 * @brief 追加一段 UART RX 数据，并尝试解析其中的完整帧。
 */
void Remote::ProcessChunk(const uint8_t* data, uint16_t len)
{
    while (len > 0)
    {
        uint16_t cap = kFrameBufSize - frame_.frame_pos_;
        uint16_t n = len > cap ? cap : len;
        std::memcpy(frame_.frame_buf_ + frame_.frame_pos_, data, n);
        frame_.frame_pos_ += n;
        data += n;
        len -= n;

        Dispatch();
    }
}

/**
 * @brief 基于当前帧缓冲区运行解析状态机。
 */
void Remote::Dispatch()
{
    if (detect_.state == DetectState::Locked) {
        HandleLocked();
    } else {
        HandleDetecting();
    }
}

/**
 * @brief 自动检测 — 驻留当前协议，接收 N 帧积累命中后锁定。
 *        失败次数达到 need_hits 则换下一协议，全部耗尽后丢字节重来。
 */
void Remote::HandleDetecting()
{
    if (detect_.probe.entry == nullptr)
    {
        detect_.probe.entry = __remote_start;
        if (detect_.probe.entry >= __remote_end) return;
        SwitchProto(detect_.probe.entry);
        detect_.probe.hits  = 0;
        detect_.probe.retry = 0;
        return;
    }

    const auto* e = detect_.probe.entry;

    if (frame_.frame_pos_ < e->frame_size) return;

    if (e->protocol->Validate(frame_.frame_buf_, e->frame_size))
    {
        detect_.probe.hits++;
        if (detect_.probe.hits >= e->need_hits)
        {
            DUST_LOG_INF("%s: hit %d/%d, lock", e->name, detect_.probe.hits, e->need_hits);
            detect_.locked     = e;
            detect_.state      = DetectState::Locked;
            detect_.fail_count = 0;
        }
        else
        {
            DUST_LOG_INF("%s: hit %d/%d", e->name, detect_.probe.hits, e->need_hits);
        }
        Consume(e->frame_size);
        return;
    }

    detect_.probe.retry++;
    Consume(e->frame_size);

    if (detect_.probe.retry >= e->need_hits)
    {
        const auto* next = e + 1;
        if (next >= __remote_end)
        {
            detect_.probe = {};
            frame_.frame_pos_ = 0;
            return;
        }
        detect_.probe.entry = next;
        detect_.probe.hits  = 0;
        detect_.probe.retry = 0;
        SwitchProto(next);
    }
}

/**
 * @brief 已锁定协议解码 — 每帧从空消息完整构造，version 由框架自增
 */
void Remote::HandleLocked()
{
    if (detect_.locked == nullptr) {
        ResetDetect();
        return;
    }
    const auto* entry = detect_.locked;

    while (frame_.frame_pos_ >= entry->frame_size)
    {
        topic::remote_to::Message frame_msg {};

        if (entry->protocol->Decode(frame_.frame_buf_, entry->frame_size, frame_msg))
        {
            frame_msg.version   = pub_.version + 1;
            frame_msg.sample_us = static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));
            pub_ = frame_msg;

            if (detect_.lost) {
                DUST_LOG_INF("reconnect %s", entry->name);
                detect_.lost = false;
            }
            detect_.last_valid_ms = k_uptime_get_32();
            detect_.fail_count = 0;
            Consume(entry->frame_size);
        }
        else
        {
            detect_.fail_count++;
            Consume(entry->frame_size);
        }

        if (detect_.fail_count >= kUnlockFailLimit) {
            ResetDetect();
            break;
        }
    }
}

/**
 * @brief 切换到指定协议的 UART 配置。
 */
void Remote::SwitchProto(const RemoteEntry* e)
{
    DUST_LOG_INF("switch to %s", e->name);
    frame_.frame_pos_ = 0;
    uart_->Reconfigure(e->protocol->GetLineCfg());
}

/**
 * @brief 遍历注册表计算帧长范围，用于自动探测帧对齐。
 */
void Remote::InitRange()
{
    detect_.min_frame_size = UINT8_MAX;
    detect_.max_frame_size = 0;

    for (const remote::RemoteEntry* e = __remote_start; e < __remote_end; e++)
    {
        if (e->frame_size < detect_.min_frame_size) detect_.min_frame_size = e->frame_size;
        if (e->frame_size > detect_.max_frame_size) detect_.max_frame_size = e->frame_size;
    }
}

/**
 * @brief 回到协议探测状态，清空锁定和候选计数。
 */
void Remote::ResetDetect()
{
    if (detect_.locked != nullptr) {
        DUST_LOG_ERR("lost %s, redetect", detect_.locked->name);
    }
    detect_.locked     = nullptr;
    detect_.state      = DetectState::Detecting;
    detect_.fail_count = 0;
    detect_.lost       = false;
    detect_.probe      = {};
}

/**
 * @brief 从帧缓冲区头部移除已消费的字节。
 */
void Remote::Consume(uint16_t len)
{
    if (len >= frame_.frame_pos_) {
        frame_.frame_pos_ = 0;
        return;
    }

    uint16_t rem = frame_.frame_pos_ - len;
    std::memmove(frame_.frame_buf_, frame_.frame_buf_ + len, rem);
    frame_.frame_pos_ = rem;
}

} // namespace remote
