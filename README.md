# services/ - 成品服务层

`services/` 位于设备模块层（`modules/`）、算法层（`algorithm/`）、数据契约（`topic/`）与用户工程线程之间。它把底层模块、控制/滤波算法和状态管理组装成**用户区可直接使用的成品服务类**。

`services/` 解决的是“常见业务链路如何开箱即用”，而不是“绑架所有用户都必须用这一套”。

## 核心原则

1. **单向依赖，不允许绑架底层向上适配**
   - `services/` 可以依赖 `modules/`、`drivers/`、`algorithm/`、`topic/`、`init/`。
   - `modules/` 与 `drivers/` 严禁反向依赖 `services/`，不承担校准策略、Flash 持久化、温控、姿态解算或 topic 发布，也不在底层使用隐式注册宏强绑定上层。
2. **外部显式注入，按需选用**
   - 底层芯片或协议由用户区通过 `Builder` / `Config` 自行构造并配置（如总线、采样率、量程），再通过 `SetSource(...)` 等接口显式注入 `services/`。
   - 用户区如果只需要底层裸数据（例如自定义高频采样或离线解码），可直接只选 `modules/`，无需启用 `services/`。
3. **不绑定具体板卡与具体芯片**
   - `services/` 只依赖最小抽象接口（如 `imu_dev::Source`），不写死 `DT_ALIAS(...)`，也不在 `Kconfig` 中强制 `select` 某一颗特定芯片。

## 目录结构

```text
services/
├── imu/
│   ├── imu.hpp / imu.cpp            ImuManager（采样调度、零偏/比例校准、发布）
│   ├── heater.hpp / heater.cpp      Heater（IMU 恒温 PID + PWM 控制）
│   └── processor.hpp / processor.cpp 姿态解算封装（Quaternion EKF）
├── CMakeLists.txt                   源文件与头文件路径接入
├── Kconfig                          服务层开关（DUST_SVC_*）
└── README.md
```

## 当前服务清单

| 服务 | 入口类 | Kconfig | 组合的底层能力 | 对外提供 |
| --- | --- | --- | --- | --- |
| `imu/` | `imu::ImuManager` | `DUST_SVC_IMU` | `imu_dev::Source`、`PWM`、`PID`、`Timer`、`QuaternionEkf`、`topic/imu_to` | 周期采样、在线零偏校准、恒温控制、姿态四元数/欧拉角发布 |

## 典型数据链（以 IMU 为例）

```text
用户区（构造 Icm42688p / Bmi088，通过 Builder 配好 SPI / ODR / 量程）
        ↓  SetSource(&dev)
services/imu（ImuManager：Init → 控温 → 校准修正 → EKF）
        ↓
topic/imu_to（zbus 发布） 或 每拍 Hook 回调
        ↓
用户业务线程
```

用户区接入示例：

```cpp
static const spi_dt_spec imu_spi = SPI_DT_SPEC_GET(DT_ALIAS(imu_spi), ...);

static icm42688p::Icm42688p imu_dev = icm42688p::Icm42688p::Builder()
                                          .Spi(&imu_spi)
                                          .AccelOdr(icm42688p::Odr::Hz1600)
                                          .GyroOdr(icm42688p::Odr::Hz1600)
                                          .Build();

static imu::ImuManager imu_mgr{};

bool thread_init()
{
    imu_mgr.SetSource(&imu_dev);
    return imu_mgr.Init(imu::ImuStartMode::Normal, {}, {}, {});
}
```

## Kconfig 与 CMake 规范

- 本层所有配置开关统一使用 **`DUST_SVC_*`** 前缀（如 `DUST_SVC_IMU`）。
- `services/Kconfig` 只声明服务自身所需的算法、外设和 topic 依赖，**不强制 `select` 具体底层芯片或协议实现**；具体选用哪颗芯片（如 `DUST_MOD_DEV_IMU_ICM42688P` 或 `DUST_MOD_DEV_IMU_BMI088`）由用户工程的 `Kconfig` / `prj.conf` 决定。
