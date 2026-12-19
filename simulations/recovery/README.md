# Kerbin 二维回收仿真

在仓库根目录执行，安装根目录 requirements.txt 即可。仿真不连接 KSP。

```powershell
python -m simulations.recovery
python -m simulations.recovery logs/recovery/recovery_20261219T172015_342475Z.csv
python -m unittest tests.test_recovery_sim
```

第一条读取文件名时间戳最新的记录。第二条固定输入，适用于复现同一实验。输入 CSV 需要同名 JSON。重复运行将更新该记录对应的分析结果，原始日志始终只读。

## 文件职责

| 位置 | 职责 |
| --- | --- |
| `ksp/telemetry.py`、`ksp/log_summary.py` | 实飞采集与快速检查 |
| `logs/recovery/` | 本机原始 CSV、JSON |
| `simulations/recovery/telemetry.py` | 读取并检查字段、采样时间和轨迹方向，统一坐标与单位 |
| `simulations/recovery/dynamics.py` | 气动力拟合、质量消耗、旋转星球上的二维积分和实测回放 |
| `simulations/recovery/sweep.py` | 离线控制策略、延迟、姿态响应及向量化参数扫描 |
| `simulations/recovery/__main__.py` | 命令入口、场景组合、生成对比图与表格 |
| `outputs/recovery/<日志文件名去掉扩展名>/` | 可重新生成的结果，和原始数据分别忽略入库 |
| `tests/test_recovery_sim.py` | 合成数据测试，无须游戏或私人存档 |

## 如何看结果

- `replay.csv` 和 `metrics.json` 比较实测、实测力积分（force）、气动拟合回放（aero）。两种回放都输入实测姿态和推力。force 直接使用记录中的气动力和质量变化，aero 按速度插值拟合的等效面积，再按动压和偏角估算气动力、按比冲计算质量流量。
- `original.csv` 和 `agl1100.csv` 为闭环计算，输入初始状态后由模型自行计算推力及倾角。纵向速度向下为正，水平速度向东为正，箭头向西倾为正。两条轨迹在首次到达质心离地 14 m 时停止，时间步为 0.02 s。
- `sweep.csv` 的 legacy_asl 为原海拔接管，legacy_agl 只改变接管高度和基准，profile 试验按剩余距离调节减速度、近地渐收倾角。gate_m 表示接管门限，ignition_agl_m 表示模型实际建立推力时的离地高度。outcome 为 gate、dry 或 timeout，分别表示到达评估高度、推进剂耗尽或超时。仅比较 gate 行的末态。进入评估高度并不表示触地成功。
- `comparison.png` 展示实测与闭环对比、不同接管高度下的合速度。三种情景的延迟分别为 60、100、40 ms，气动力倍率为 1、0.9、1.1，姿态响应倍率为 1、0.75、1.25。扰动是人为设定的敏感性试验，不是概率区间。

## 模型边界

本模型针对当前 B1040.7 近赤道向东返回。仅保留向东与竖直两个分量，忽略南北速度，倾角使用一阶跟踪与经验气动回正项，未模拟滚转、发动机逐台动态、着陆腿和碰撞。地形根据记录的海拔减离地高度，沿经度换算的东向路程插值。密度、最大推力、比冲按海拔插值，离开记录范围后取最近端点。气动与姿态系数来自同一航次，低于记录最低速度的部分尤其不确定。

original.csv 保留海拔 1,000 m 的历史对照，agl1100.csv 对应旧版离地 1,100 m 接管策略。两者均为离线近似，假定 Ki 为零、80% 油门上限、14 m 评估高度，且最后 2 km 内未触发高速再入点火。修改实飞控制后应同步检查对照策略。换载具、逆向飞行、大幅侧飞或部署状态改变时需要另行校准。新存档的独立实飞才可检验预测精度。

## 末段速度控制 v2

运行 `python -m simulations.recovery.terminal`，可在命令后指定 CSV。新增的 terminal.py 和实飞共用 ksp/terminal.py 的分段速度、油门保护和横向制动公式。输出 terminal_old、nominal、slow、fast 四份 CSV。old 为历史 1100 m 控制器。新方案按 60、100、40 ms 延迟，姿态响应倍率 1、0.65、1.5，气动力倍率 1、0.9、1.1 比较。模型加入了角速度状态和近似的矢量力矩，控制力矩和气动回正力矩均为经验估计。东西速度符号取自遥测中的东向分量，允许末段向西回漂 100 m 以内。质量减干重仅作估计，不能代替可用推进剂读数。
