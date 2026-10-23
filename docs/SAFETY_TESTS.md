# 安全相关测试

[项目首页](../README.md) · [安装与使用说明书](../README_USER_GUIDE.md) · [文档导航](README.md)

本文面向维护者，说明无硬件测试的范围、运行方法和验收边界。日常启动见 [安装与使用说明书](../README_USER_GUIDE.md)，统一从 `./app.sh` 打开控制台。测试通过不能代替急停、CAN 映射、负载和真机控制验证。

**本页目录**

- [一、测试契约与阈值](#一测试契约与阈值)
- [二、已经覆盖的行为](#二已经覆盖的行为)
- [三、运行无硬件检查](#三运行无硬件检查)
- [四、验证结果如何表述](#四验证结果如何表述)

## 一、测试契约与阈值

测试约定集中在 [tests/safety_contract.hpp](../tests/safety_contract.hpp)，生产值还应与对应实现核对。修改阈值时更新契约与生产一致性检查，避免在 Python 测试中重复维护数值。

| 契约常量 | 值 | 含义 |
| --- | --- | --- |
| `kQuestTimeoutSec` | 0.15 s | Quest 超时保持的测试边界 |
| `kSolveFailFreezeCount` | 30 | 连续 IK 失败计数使用 `>` 比较 |
| `kContractCanFeedbackMaxAgeMs` | 150 ms | 年龄超过该值视为过期，等于时仍有效 |
| `kCanErrorCodeMaxOk` | 1 | `error_code > 1` 作为故障；状态码含义仍需按现用固件确认 |
| `kElbowUrdfUpperRad` | 2.443461 rad | 左右第四关节的 URDF 上限 |

`human_mimic_clutch_test` 等名称是共用控制实现的内部名称，不表示界面还提供 `human_mimic` 模式。当前界面模式见 [Quest 宇树参考模式](Quest宇树参考模式.md)。

## 二、已经覆盖的行为

| 主题 | 主要检查 | 对应源码或测试 |
| --- | --- | --- |
| Grip 与断流 | 超时、短暂掉帧、持续握持恢复和真实松握重接；恢复不降低保持目标 | [离合测试](../tests/test_human_mimic_clutch.py)、[断流恢复说明](TELEOP_GRAVITY_FF.md) |
| CAN 反馈 | 无反馈、超龄、故障码及边界值；生产阈值与契约一致 | [CAN 契约测试](../tests/test_can_feedback_contract.py) |
| 安全过滤 | 非有限值保持有限参考、URDF 位置限位、尺寸不匹配及停止锁存 | [安全过滤测试](../tests/test_safety_filter_contract.py) |
| 周期调度 | 周期迟到后从当前时刻安排下一拍，不连续补运行过期回调 | [周期测试](../tests/test_periodic_deadline.py) |
| 重力前馈 | 实测角计算、渐入、限幅、停止清零、遥测与下发一致 | [重力前馈测试](../tests/test_teleop_gravity.py) |
| 回放 | 文件校验、起手与重定时、限速和停止等回归 | [测试目录](../tests/)、[回放说明](动作录制与轨迹回放.md) |

安全过滤器中配置为 0 的速度或力矩限制表示该项未启用，不能据此声称电机所有输出都受到总力矩约束。回放的实测速度和跟踪误差检查位于对应控制路径，区别见 [J7 回放控制](J7_REPLAY_ALIGNMENT.md) 与 [重力限幅原理](重力补偿原理与实践教程.md)。

## 三、运行无硬件检查

先按 [说明书第二章](../README_USER_GUIDE.md#二获取与安装) 安装依赖。在项目根目录执行构建和检查，不会通过这些命令启动真机控制：

```bash
cmake -S . -B build -DPython3_EXECUTABLE="$PWD/.venv/bin/python"
cmake --build build -j2
QT_QPA_PLATFORM=offscreen .venv/bin/python -m unittest discover -s tests -v
node tests/test_quest_session.cjs
git diff --check
```

部分 Python 测试调用已编译的 C++ 目标；先查看是否因缺少构建或可选依赖而跳过，不能只看最终退出码。Qt 检查使用项目 `.venv` 和离屏平台，避免系统 Python 缺少 PySide6 导致跳过。

持续集成配置见 [tests.yml](../.github/workflows/tests.yml)。当前作业在 Ubuntu 24.04 上安装 ROS Jazzy 的 KDL 依赖、构建指定测试及控制目标，再执行 Python 与 Node 检查。它与日常建议的 Ubuntu 22.04 / ROS Humble 部署环境不同；完整依赖与目标列表以工作流文件为准。

## 四、验证结果如何表述

记录实际命令、运行环境、通过和跳过数量，以及是否连接硬件。历史结果按当时版本解读，见 [2026-10-12 整合记录](INTEGRATION_20261012.md)，不能替代当前提交的测试结果。

仿真可检查状态切换、参考轨迹、限位和文件流程；电机输出、CAN 延迟、温升、负载响应与急停回路需要在目标设备上单独验收。报错时先保留 [完整日志](实时日志使用说明.md)，不要为了让测试或动作通过而临时提高保护阈值。

## 相关文档

- [实时日志使用说明](实时日志使用说明.md)
- [2026-10-12 分支整合记录](INTEGRATION_20261012.md)

[返回文档导航](README.md) · [返回项目首页](../README.md)
