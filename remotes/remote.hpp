/**
 * @file remote.hpp
 * @author qingyu
 * @brief 遥控器接收机服务 — 线程内协议探测与解析
 * @version 0.8
 * @date 2026-12-14
 */

#pragma once

#include <cstdint>
#include "thread.hpp"
#include "uart.hpp"
#include "remote_to.hpp"

namespace remote {

class RemoteProtocol
{
public:
    const uart_config& GetLineCfg() const { return line_cfg_; }

    /**
     * @brief 帧解码
     * @param buffer  原始帧数据
     * @param len     帧长度
     * @param pub     输出消息
     */
    virtual bool Decode(const uint8_t* buffer, uint8_t len, topic::remote_to::Message& pub) = 0;

    /**
     * @brief 帧内容校验 — Remote 协议锁定用，Decode 不碰 Validate
     * @param buffer  原始帧数据
     * @param len     帧长度
     * @return true   校验通过
     */
    virtual bool Validate(const uint8_t* buffer, uint8_t len) = 0;

protected:
    uart_config line_cfg_ {};
};

enum class Priority : uint8_t
{
    High = 0,
    Medium,
    Low,
};

struct RemoteEntry
{
    const char*     name;
    uint16_t        frame_size;
    RemoteProtocol* protocol;
    Priority        priority;
    uint8_t         need_hits;
};

class Remote final
{
public:
    static constexpr k_timeout_t kPollWait = K_MSEC(50);

    bool Init(UartDma& uart)
    {
        uart_ = &uart;
        detect_.state = DetectState::Detecting;
        InitRange();
        ResetDetect();
        ready_ = true;
        return true;
    }

    bool Start(ThreadPrio prio = ThreadPrio::Normal)
    {
        if (!ready_) return false;
        thread_.Start(TaskEntry, K_NO_WAIT, prio, this, "remote", {OnRetry, OnExit, ThreadFaultPolicy::Recover});
        return true;
    }

    /**
     * @brief 暂停 / 恢复解析线程
     */
    void Pause()  { thread_.Pause(); }
    void Resume() { thread_.Resume(); }

    /**
     * @brief 本帧已发布的消息
     * @return 消息引用
     */
    const topic::remote_to::Message& GetMessage() const { return pub_; }

    /**
     * @brief 每帧回调，由用户区设置
     *
     * 在 zbus 发布之后调用，用户区通过自己持有的实例访问本帧数据。
     */
    using Hook = void (*)();

    /**
     * @brief 设置每帧回调
     * @param hook 回调函数，nullptr=不调用
     */
    void SetHook(Hook hook) { hook_ = hook; }

private:
    static constexpr uint16_t kFrameBufSize    = 64;
    static constexpr uint8_t  kUnlockFailLimit = 5;
    static constexpr uint32_t kRemoteTimeoutMs = 100;

    enum class DetectState : uint8_t
    {
        Detecting,
        Locked,
    };

    struct Probe
    {
        const RemoteEntry* entry = nullptr;
        uint8_t            hits  = 0;
        uint8_t            retry = 0;
    };

    struct {
        DetectState        state          = DetectState::Detecting;
        uint8_t            fail_count     = 0;
        uint32_t           last_valid_ms  = 0;
        uint8_t            min_frame_size = 0;
        uint8_t            max_frame_size = 0;
        bool               lost           = false;
        const RemoteEntry* locked         = nullptr;
        Probe              probe          {};
    } detect_ {};

    struct {
        uint8_t  frame_buf_[kFrameBufSize] {};
        uint16_t frame_pos_ = 0;
    } frame_ {};

    topic::remote_to::Message pub_ {};
    UartDma*                  uart_   = nullptr;
    bool                      ready_  = false;
    Hook                      hook_   = nullptr;
    Thread<2048>              thread_ {};

    void SwitchProto(const RemoteEntry* e);
    void InitRange();
    void ResetDetect();
    void Consume(uint16_t len);
    void HandleLocked();
    void HandleDetecting();
    void Dispatch();
    void ProcessChunk(const uint8_t* data, uint16_t len);

    static bool OnRetry(void* context);
    static void OnExit(void* context);

    TaskResult Task(void* context);

    static TaskResult TaskEntry(void* context)
    {
        return static_cast<Remote*>(context)->Task(context);
    }
};

/**
 * @brief 注册遥控器协议到 .remote 链接段
 */
#define REGISTER_REMOTE(RemoteType, frame_size_, priority_, lock_score_, name_)     \
    static RemoteType kRemoteProtocol_##name_;                                      \
    static const remote::RemoteEntry kRemoteEntry_##name_                           \
    __attribute__((used, __section__(".remote"))) = { #name_, frame_size_, &kRemoteProtocol_##name_, priority_, lock_score_ }

} // namespace remote
