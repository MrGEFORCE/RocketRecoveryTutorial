# Rocket Recovery Tutorial

[Mr_GEFORCE](https://space.bilibili.com/22746431) 的 KSP 可回收火箭教程、离线仿真与四轴矢量飞行器。以下命令均从仓库根目录运行，开发环境为 Python 3.12。

| 视频 | 程序 | 资源 |
| --- | --- | --- |
| [火箭发射与回收](https://www.bilibili.com/video/BV1kz4y1G7x8/) | [发射](ksp/launch.py) · [回收](ksp/recovery.py) | [B1040.7](assets/craft/B1040.7.craft) · [设计检查单](docs/rocket_checklist.txt) |
| [四轴矢量飞行器](https://www.bilibili.com/video/BV1CaF6eVEJM/) | [Pacifier 使用说明](pacifier/readme.md) | [rocketDrone](assets/craft/rocketDrone.craft) |

[工作区重构说明](docs/workspace-refactor.md) · [回收实验记录](docs/recovery-experiments.md)

社区玩家贡献的 [Visual Studio 下使用 vcpkg 编译 kRPC C++ 的说明](docs/krpcCppVcpkg)收录了两种构建方式及配套的 CMake 示例。

## 离线学习

安装 `python -m pip install -r requirements.txt`。下列示例无需 KSP。

| 命令 | 观察内容 |
| --- | --- |
| `python -m tutorials.signals` | NumPy 采样和绘图 |
| `python -m tutorials.ideal_pid` | 理想化系统的阶跃响应 |
| `python -m tutorials.hover basic` | 高度、速度、油门和剩余质量 |
| `python -m tutorials.hover kp` | 五组增益对比，换成 `ki` 或 `kd` 可扫描其他参数 |
| `python -m tutorials.hover noise` | 对比无扰动和固定随机种子的高度扰动 |
| `python -m simulations.descent` | 垂直末段减速，使用原教程的[速度反馈控制器](velocity_pid.py) |
| `python -m simulations.air_resistance` | 二维无动力下降中的阻力与过载 |
| `python -m simulations.landing_3d` | 先在 120 m 高度附近对准目标，再下降至 100 m，未模拟触地 |

旧版 basicPID 和 Kp、Ki、Kd、噪声示例合并到 [hover.py](tutorials/hover.py)。基础示例采用原标注的 20 kg/s 满推力耗油率，现已补乘时间步长，曲线会与旧版不同。扫参和扰动示例保留 200 kg/s。另有 [Simulink 悬停模型](simulations/simulink/hover.slx)。

## KSP 实机联调

先保存游戏，加载对应载具，启动 kRPC 服务。单箭脚本会立即操作当前载具的油门、动作组或分级。默认连接本机 50000/50001 端口。

```powershell
python -m pip install -r ksp/requirements.txt
python -m tutorials.connect
```

1. 确认版本号返回正常。检查中文部件名称、分级和动作组 8、9。原 starShipLaunch.py 对应 `python -m ksp.launch`。
2. 分离后确认当前控制对象为助推器，再运行 `python -m ksp.recovery`，对应原 starShipRecovery.py。B1040.7 标称运力 63 t，轻载也会影响轨迹。分离速度 1600 m/s 为经验值，应按载荷调整燃料和参数。
3. Pacifier 需另载入 rocketDrone 并保留引擎与转轴标签。运行 `python -m pip install -r pacifier/requirements.txt`，再运行 `python -m pacifier.widget`。航向控制使用 simple-pid，Qt 每 50 ms 请求一次更新。联调重点为跨 0° 航向、模式切换和界面响应。

[kOS 自动着陆脚本](ksp/kos/bst-pidloop.ks) 在游戏内执行。[自动驾驶实验](experiments/autopilot.py) 依赖 experiments/requirements.txt，运行 `python -m experiments.autopilot` 会接管当前载具姿态，独立于主教程。

### 回收控制与状态栏

回收脚本使用 SciPy 的 Rotation 处理 kRPC 的 (x, y, z, w) 四元数。接管后关闭内置自动驾驶与 SAS，开启 RCS，打开动作组 8。控制器沿反向速度目标延续接管时的横轴方向，分开计算箭头指向误差与绕箭体纵轴的扭转误差，再根据机体系角速度反馈控制三个轴。滚转没有固定的地平线零度目标。参数位于 [attitude.py](ksp/attitude.py)，三个分量依次为俯仰、滚转、偏航。

进入 FINAL 后采用 [末段速度与姿态控制](ksp/terminal.py)。分别用北、东速度和当前倾斜量计算反向制动指向，在横向速度过零前开始回正。450–350 m 内逐步将俯仰、偏航的角度增益从 0.85 提高至 1.3，角速度反馈从 3 提高至 12。400 m 以下 KS-25 矢量限幅从 20% 增加到 65%。滚转控制独立。终端 H 为水平速率（m/s），tilt 为偏离天顶的角度。

终端以约 5 Hz 原地刷新。ENTRY 为再入段，FINAL 为末段。R 为滚转误差，随后为滚转角速度和归一化输入 u。I 是滚转积分对控制输入的贡献，限幅 ±0.10，仅在指向误差和滚转误差均小于 8°、滚转速率低于 1°/s 时累积。P、Y 为指向误差的机体系分量，T 为油门。若 u 长时间保持 ±1 而滚转仍在加速，检查控制方向、RCS 余量和可用滚转力矩。

#### Kerbin 存档的经度修正

默认运行 `python -m ksp.recovery` 时，[经度修正](ksp/kerbin.py) 假定同一存档不修正落点为 W36°01′59″，当前直接指定目标经度 W39.10°。修正量参考 175840 航次的原始预测 W36.90240° 和实测 W37.56651°，两者差值在未修正至该航次之间线性插值，超过该范围不再放大补偿。仅适用于 Kerbin 近赤道向东返回。换存档、已执行过修正或只想对照末段时，使用 `python -m ksp.recovery --no-correction`。请在一级分离后、海拔 40 km 以上启动。

从开始下降且仍在目标以西时尝试朝西转向（ALIGN）。对准至 6° 内开始 BRAKE，按当前经度、海拔、地表速度、天体自转及近似阻力预测下程距离，以上次落点校准模型偏差。偏离正西超过 6° 时暂停推力并保持 REALIGN，回到 3° 以内恢复。预计偏东量不超过 500 m、低于 40 km 或首次点火后经过 12 游戏秒（含暂停）时结束修正。累计 Δv 只记录，不限幅。JSON 的 `correction` 包含点火与关机经度、持续时间、累计 Δv、预测落点经度、剩余偏东距离、退出原因及逐次预测记录。只修正经度，500 m 为预测关机阈值，实际误差受气动、剩余燃料和存档一致性影响。不会搜索或控制标记飞机。

#### 末段制动

离地高度（AGL）降到 1,850 m 时进入末段控制，实际点火时刻取决于速度反馈和制动保护。日志 JSON 用 `terminal.final_agl_m` 记录接管门限。跟踪分段下降速度曲线，结合重力、姿态、推重比和减速前馈计算油门。1,850 至 1,550 m 之间的油门上限从 35% 逐渐放开至 80%。150 m 以下按每米 0.35 m/s 收缓，15 m 时目标下降速度 2 m/s。GUARD 表示剩余制动距离不足，按实时质量、可用推力和姿态提高油门下限。down 为向下速度（m/s），实际推力和可用推力记录在 CSV。已着陆或溅落时退出；离地 14 m 内仅在下降速度不超过 5 m/s 时提前关机，低速关机并不代表已触地。按 Ctrl+C 也会尝试将油门与三轴输入归零并关闭 RCS。

### 末段遥测与复盘

正常运行 `python -m ksp.recovery` 即可。日志在启动时建立，离地高度（质心至地表或海面）≤ 2000 m 才写数据，直至脚本退出。每次在 `logs/recovery/` 生成同名 UTC 时间戳 CSV 和 JSON，不覆盖旧记录。仅需关闭日志时加 `--no-log`。日志开关和 `--no-correction` 互相独立。

```powershell
python -m ksp.log_summary
python -m ksp.log_summary logs/recovery/recovery_20261219T120000_000000Z.csv
```

第一条查看最新记录，第二条中的文件名换成需要对比的那次。摘要列出末段第一次观测到油门指令超过 1%、推力超过 1 kN、制动保护介入的高度和最后八帧。最后有效帧可能早于碰撞。脚本低速关机后不继续采集。

| 数据 | 单位与解释 |
| --- | --- |
| ut_s、wall_s | 游戏 UT 和本地单调时钟相对启动秒数。按 kRPC 流更新采样，相邻重复 UT 去重。仿真用实际 UT 差值，不假定固定帧率 |
| cmd_ut_s、cmd_wall_s、control_dt_s | 最近已发出的控制指令对应的缓存 UT、本地发送时间、控制循环周期。控制和数据流异步，同一指令可能跨多行 |
| agl_m、asl_m、vertical_mps、horizontal_mps | 离地高度、海拔、垂直速度（向上为正）、水平速率。v_* 是控制器采样时的速度分量 |
| mass_kg、thrust_n、available_n、isp_s | 质量、实际推力、可用推力、比冲。LiquidFuel 和 Oxidizer 为游戏资源单位 |
| stage、pid_cmd、guard_floor、throttle_cmd、throttle_read | 阶段、限幅前速度控制输出、保护请求、发出的油门和游戏回读。进入末段前 PID 与保护列留空 |
| aero_*、drag_*、lift_* | 局部向上、向北、向东的气动合力、阻力和升力分量（N），不要将合力与分力重复相加。另有密度、动压、静压、马赫数、攻角和侧滑角 |
| nose_*、target_*、quat_*、omega_* | 局部坐标的箭头与目标单位向量、xyzw 四元数、角速度（rad/s）。三轴误差为机体系弧度，控制输入为 -1 到 1 |

JSON 保存控制参数、天体及载具信息、结束原因、缺测和队列丢帧统计。CSV 由后台线程逐行刷新。可选数据流缺失时对应列留空。进程被强制结束时 JSON 可能仍为 recording，分析以 CSV 已写入的完整行为准。若载具摧毁导致 kRPC 报错，请保留同名的两个文件。

### 二维回收仿真与参数扫描

当前末段方案运行 `python -m simulations.recovery.terminal`，对比旧版、标称、慢响应和快响应情景。到达质心离地 15 m 结束，未模拟触地。

历史参数扫描运行 `python -m simulations.recovery`，读取最新遥测，将回放、闭环轨迹、参数扫描和对比图写入 `outputs/recovery/<记录名>/`。计算过程不连接 KSP。详见[文件结构、复现命令和模型适用范围](simulations/recovery/README.md)。

## 多载具控制（历史参考）

[原视频](https://www.bilibili.com/video/BV1294y137kt/) · [Python](multi_rocket/launch.py) · [C++](multi_rocket/cpp)

该示例独立于单箭回收。确认 kRPC 返回的前四艘载具均为目标后，运行 `python -m multi_rocket.launch` 或下方编译的 multi.exe。

Windows x64 下使用 CMake 3.21+、VS 2022、kRPC C++ 0.5.2 和 Protobuf 3.21.12。将 KRPC_ROOT 指向含 include、protobuf/include、Debug 和 Release 的已编译 kRPC 目录，将 VCPKG_ROOT 指向 vcpkg 根目录。当前 MSVC 运行库选项与本地静态 kRPC 库一致（/MT、/MTd）。

```powershell
cmake -S multi_rocket/cpp -B build/multi_rocket -G "Visual Studio 17 2022" -A x64 "-DKRPC_ROOT=$env:KRPC_ROOT" "-DCMAKE_PREFIX_PATH=$env:VCPKG_ROOT/installed/x64-windows"
cmake --build build/multi_rocket --config Debug
cmake --build build/multi_rocket --config Release
```

## 回归测试

```powershell
python -m pip install -r requirements.txt -r pacifier/requirements.txt
python -m unittest discover -v
```

测试使用模拟 kRPC 连接和离屏 Qt 窗口。真实飞行轨迹、部件匹配、OpenGL 显示及控制周期需要在游戏中验证。

[参考资料](docs/references.txt) · 连接检查、阻力、三维轨迹及自动驾驶实验整理自 python_global 的 rocket 子目录（迁移时版本 e2b6ae9）。

## 凸优化

软着陆轨迹规划参考论文 [Lossless Convexification of Nonconvex Control Bound and Pointing Constraints of the Soft Landing Optimal Control Problem](docs/convex-optimization/lossless-convexification-soft-landing.pdf)（PDF）。当前回收控制器使用分段速度曲线和姿态反馈，未实现论文中的优化算法。

## English quick start

Run commands from the repository root. Install the root requirements for offline simulations. Use `python -m tutorials.hover kp` for a PID gain sweep. For KSP, install ksp/requirements.txt and check the connection with `python -m tutorials.connect`. The launch and recovery modules control the active vessel immediately. Select the booster after separation before starting recovery. B1040.7 is rated for 63 t. Lighter payloads may also require trajectory or fuel adjustments.
