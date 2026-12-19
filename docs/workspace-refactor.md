# 工作区重构说明

多年间断开发后，教程、试验和实飞脚本散落在本仓库与 `python_global/rocket`。这次以教程和完整的 Pacifier 为保留重点，将通用示例、离线模型和 KSP 控制分开。单箭回收的参数、失败航次和成功判据见[回收实验记录](recovery-experiments.md)。

## 旧文件去哪里了

| 原入口或内容 | 新位置 | 用途与变化 |
| --- | --- | --- |
| basicCoding.py、simulations/idealPID.py | [signals](../tutorials/signals.py)、[ideal_pid](../tutorials/ideal_pid.py) | 采样绘图、理想系统阶跃响应 |
| basicPID、discussOnKp/Ki/Kd、whiteNoise | [tutorials/hover.py](../tutorials/hover.py) | 共用积分与绘图流程，参数选择 basic、kp、ki、kd、noise |
| descendingModel.py、simulink/hover.slx | [descent](../simulations/descent.py)、[悬停模型](../simulations/simulink/hover.slx) | 保留垂直下降实验和 Simulink 模型 |
| starShipLaunch.py、starShipRecovery.py | [launch](../ksp/launch.py)、[recovery](../ksp/recovery.py) | 发射和回收分开启动，载具相关操作放在 ksp 下 |
| KOS、craft、urls.txt、resuableRocketCheckList.txt | [kOS](../ksp/kos)、[载具](../assets/craft)、[资料](references.txt)、[检查单](rocket_checklist.txt) | 将游戏资源和阅读材料分开 |
| pacifier/widget.py、supportFuncs.py | [Pacifier](../pacifier/readme.md)、[support.py](../pacifier/support.py) | 保留界面、模式与控制功能，改用包内导入 |
| krpcMultiRocket_python、krpcMultiRocket_cpp | [multi_rocket](../multi_rocket) | 多载具历史专题，独立存放示例代码和测试 |

从 `python_global` 的 `e2b6ae9` 版本一次性迁入以下内容。原仓库不受影响，两个目录没有自动同步机制。

| rocket 下的源文件 | 本仓库入口 |
| --- | --- |
| connect.py | `python -m tutorials.connect` |
| airResistance.py | `python -m simulations.air_resistance` |
| 3D_landing_trace_simulation.py | `python -m simulations.landing_3d` |
| apTest.py | `python -m experiments.autopilot`，会接管当前载具 |

原 tf_test 目录中的[软着陆最优控制论文](convex-optimization/lossless-convexification-soft-landing.pdf)归入凸优化资料。TensorFlow 探索脚本 tf.py 未迁入，原版保留在 python_global 的 e2b6ae9 版本中。

移除失败的 C++ 嵌入 Python 原型及仓库内 DLL。多载具示例保留 Python 和纯 C++ 两条实现，CMake 从本机依赖目录查找库，详见[当前构建命令](../README.md#多载具控制历史参考)。单箭流程不依赖此目录。

社区玩家贡献的 [Visual Studio 与 vcpkg 构建说明](krpcCppVcpkg)保留在 docs 下，供使用 kRPC C++ 的开发者查阅。

## 会影响旧结果的变化

- 常规 PID 统一使用 simple-pid。三维模型按旧公式换算积分增益。垂直下降实验保留[直接读取速度的控制器](../velocity_pid.py)，避免把速度反馈改成误差差分。KSP 末段另有独立的速度曲线和姿态控制。
- 悬停基础示例的质量消耗补乘时间步长，满推力耗油率为 20 kg/s。扫参与噪声示例仍用 200 kg/s。对比旧曲线时要同时核对步长和耗油率。
- Pacifier 用 Qt 定时器每 50 ms 请求更新，航向控制使用 simple-pid。离屏测试覆盖按键、模式与跨零度航向，实际刷新周期及部件标签仍需在 KSP 中确认。

## 如何运行与验证

在仓库根目录用 Python 3.12 执行 `python -m 包名.模块名`，让 Python 从根目录解析包和相对导入。各入口和实飞前检查见 [README](../README.md)。

```powershell
python -m pip install -r requirements.txt -r pacifier/requirements.txt
python -m tutorials.hover kp
python -m unittest discover -v
```

根依赖用于离线学习，Pacifier 依赖包含 ksp/requirements.txt。只做单箭联调可单独安装后者。自动驾驶实验另用 experiments/requirements.txt。

本次迁移后 43 项测试通过，多载具 C++ 在 Windows x64 上完成 Debug 和 Release 构建。测试采用模拟 kRPC 和离屏 Qt，构建验证不包含多载具实飞。日志、分析输出及构建产物分别留在本机的 logs/recovery、outputs/recovery 和 build 下。
