# OpenArm Teleop

使用 Quest 手柄控制 OpenArm 双臂，在同一个 Qt 控制台中完成仿真、真机遥操作、动作采集、回放和数据集导出。基础遥操作不依赖 ROS；可选 MoveIt 规划需要 ROS 2 Humble。

**统一启动入口：`./app.sh`。** 启动后在界面中选择功能。第一次使用请按 [安装与使用说明书](README_USER_GUIDE.md) 完成安装，再从仿真开始。

## 第一章 项目功能

| 功能 | 用途 |
| --- | --- |
| 仿真遥操 | 在 MuJoCo 中检查 Quest 连接、双臂跟随及夹爪方向 |
| 真机遥操 | 通过 CAN FD 控制双臂，默认左臂 `can1`、右臂 `can0` |
| 录制与数据管理 | 按批次采集，标记成功/失败、重采、管理相机并导出数据集 |
| 动作回放 | 在界面选择片段，先到达起手位置，再播放、暂停或循环 |
| 零重力与标定 | 重力补偿辅助拖动示教，以及模型初值、自动微调、惯量和摩擦辨识 |
| MoveIt 规划 | 在 RViz 中规划，支持仿真与真机执行及软硬档位选择 |

## 第二章 安装

以下命令在项目根目录执行。建议使用 Ubuntu 22.04 桌面环境；需要 CMake 3.22 及以上、C++17、Python 虚拟环境和可用 OpenGL。

```bash
sudo apt update
sudo apt install -y build-essential cmake python3 python3-venv python3-dev \
  libeigen3-dev liborocos-kdl-dev libkdl-parser-dev liburdfdom-dev \
  libyaml-cpp-dev libglfw3-dev libgl1-mesa-dev can-utils iproute2 openssl
./install.sh
```

安装脚本创建项目内 `.venv`，安装 MuJoCo、PySide6、WebSocket/WebRTC 和数据处理依赖。视频采集或导出另需 `ffmpeg`。首次从界面启动控制模式时会构建对应程序，需等待完成。

完整获取、环境检查、可选 IPOPT、MoveIt 依赖和目录迁移步骤见 [说明书第二章](README_USER_GUIDE.md#二获取与安装)。

## 第三章 启动与第一次仿真

```bash
./app.sh
```

1. 在“遥操作”页选择“仿真遥操”，点击“启动”。
2. 等待编译、MuJoCo 窗口和起手动作完成，展开日志检查状态。
3. 将 Quest 与电脑接入同一局域网，在头显浏览器打开界面提供的 `https://<电脑IP>:8443`。
4. 开始追踪，握住对应手柄的 Grip，小幅检查左右臂方向；前扳机扣下闭合夹爪，松开张开。
5. 完成后点击“停止并释放”。

控制台使用宇树参考 `unitree_style` 和绝对朝向标定。第一次握 Grip 建立朝向关系，之后松开再握只重锚位置；握 Grip 时右手 A+B、左手 X+Y 可重标朝向。Quest 页面用于手柄追踪，相机画面在电脑控制台预览。

连接与证书处理见 [说明书第四章](README_USER_GUIDE.md#四连接-quest-与操作)。

## 第四章 控制台操作导航

| 页面或区域 | 操作 |
| --- | --- |
| 顶栏 | 查看运行与录制状态，启动当前模式，停止并释放 |
| 遥操作 | 选择仿真/真机/MoveIt/零重力，设置 CAN、安全确认、Quest 地址及相机 |
| 录制 | 填批次，开始录制、结束本条、标记成功或失败、丢弃重录 |
| 数据 | 浏览批次与片段，改标签、重采、导出，选择“回放此条” |
| 回放 | 选片段和仿真/真机，到达起手位置后开始，支持暂停及循环 |
| 重力 | 使用 URDF 初值、自动微调、惯量标定、摩擦辨识 |
| 电机 | 读取 EEPROM 参数，不使能、不驱动机械臂 |
| 底部日志 | 展开、过滤、查找、暂停显示或打开独立窗口，日志保存在本机 |

采集流程是“填批次 → 启动遥操 → 开始录制 → 结束本条 → 标注 → 检查导出”。手柄快捷键、拖动示教、回放及相机设置见 [完整说明书](README_USER_GUIDE.md)。

## 第五章 真机操作要点

先完成仿真检查，再在界面选择“真机遥操”。核对 **左 `can1`、右 `can0`**、CAN FD 1 Mbit/s / 5 Mbit/s，确认供电、零位、负载、工作区及硬件急停。完成安全确认后点击“启动”，界面按需请求 sudo 权限配置 CAN。

**启动会执行起手轨迹；停止并释放会失能，机械臂可能下落。** 起手完成后再握 Grip。结束时先停录并标注，把手臂可靠支撑后再释放。松 Grip 是保持参考位置，不能替代硬件急停。多个控制模式不能同时占用同一组电机。

标定会访问较大姿态范围，不执行桌面避障；写入会覆盖当前参数，开始前备份 `config/gravity_comp.yaml`。真机准备和操作顺序见 [说明书第五章](README_USER_GUIDE.md#五真实机械臂操作)。

## 第六章 文件与文档

| 路径 | 内容 |
| --- | --- |
| `config/` | CAN、相机、重力与控制配置 |
| `assets/`、`models/` | URDF、起手动作与 MuJoCo 场景 |
| `recordings/sessions/` | 按批次保存的片段和导出数据集 |
| `recordings/trash/` | 丢弃重录回收站 |
| `recordings/hm_logs/` | 控制器日志 |
| `recordings/gravity/` | 重力标定与摩擦辨识日志 |
| `src/`、`control/` | C++ 控制核心与可执行程序源码 |
| `script/openarm_app/`、`quest/` | Qt 控制台与 Quest 客户端/桥接 |

- [专题文档导航](docs/README.md)：按操作任务、原理、故障与历史记录查找文档。
- [安装与使用说明书](README_USER_GUIDE.md)：按章节完成安装、连接、真机、录制、回放、导出和故障排查。
- [动作录制与轨迹回放](docs/动作录制与轨迹回放.md)：录制文件、轨迹处理及回放细节。
- [实时日志使用说明](docs/实时日志使用说明.md)：日志界面、检索和归档。
- [控制参数与标定说明](docs/控制参数与标定说明.md)：重力前馈、标定约束及 MoveIt 柔顺参数。
- [重力补偿原理与实践教程](docs/重力补偿原理与实践教程.md)、[自动重力标定流程说明](docs/自动重力标定流程说明.md)：模型与标定方法。
- [Quest 宇树参考模式](docs/Quest宇树参考模式.md)：跟随映射和求解器实现。
- [安全测试](docs/SAFETY_TESTS.md)：测试范围、依赖与限制。

## 第七章 许可证

项目采用 [Apache-2.0](LICENSE-APACHE)，第三方 CAN 代码许可见 [third_party/openarm_can/LICENSE.txt](third_party/openarm_can/LICENSE.txt)。
