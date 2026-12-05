# 7 kg EL05 项目改动总览

整理时间：2026-12-05。范围是 `E:\OneDrive\Desktop\_webots` 工作区，以及只读引用的生产工程 `E:\OneDrive\Desktop\HAL`。

## 一句话状态

仿真侧已能无按键站住，并可用电流步态完成**后退、左右平移、左右转向**；**前进只原地摆动、没有净位移**，仍未通过。生产 HAL 代码本轮未改，也没有任何硬件烧录。

## 1. 生产 HAL（只读引用，本轮未改）

- 本会话只读取 `RCS_Template_F407\RCS\user\robot` 下的文件，没有写入。该目录最近一次写入是 12-05 12:37（`Motor/edulite05.c`、`edulite05.h`、`Foot_mode_control.c`、`robot_config.h`），属于更早的纯电流改造工作。
- 当前 HAL 侧的限流接口是 `EL05_CURRENT_LIMIT_A`、`EL05_CURRENT_RISE_A_PER_S`，在 `robot_config.h` 里默认给 `0.0f`，具体数值由编译配置注入，所以 HAL 本身不含 7 kg 参数结论。
- `robot_task.c` 仍按停机触发清零并作废关节电流参考；这条行为是判断"自启动是否成立"的关键，本轮沿用未动。

## 2. Webots 控制器 `controllers/my_controller`

主要改动集中在三个文件。

### `hal_webots/webots_platform.c`

| 位置 | 改动 | 目的 |
|---|---|---|
| `--profile-7kg` 分支 | 启用电流外环 `current_profile`，并识别 `STAND_LOAD` 演示节点 | 让 7 kg 世界走纯电流路径 |
| 每轴电流输出 | 关节误差算力矩后过 `EduLite05_LimitCurrent(request, cap, 0.67, 1.5, …, 6.0, dt)`，再乘 0.67 得到力矩施加给电机 | 幅值与上升率双重限流 |
| 膝支撑前馈 | `support_bias = -0.15 N·m`，仅当 KFE 目标小于 0.75 rad 时按比例给予 | 缩短承重力臂、保留电流余量 |
| 启动加载 | 通过 `STAND_LOAD` 的 `gravity` 字段，1.5 s 后 2 s 内把重力升到 9.81，完成后停止写 | 站着交接全重，而不是从零电流硬接 |
| 步态 `profile7_step` / `profile7_reference` | 四拍顺序迈步，周期 1.75 s，摆动占比 0.19，腿序 FL→RR→FR→RL | 只抬一条腿，保留三腿支撑 |
| 步态参数 | 前进步幅 0.011 m、后退 0.008 m；膝 `-0.155 + 0.43·lift`；髋 `0.5·knee`；俯仰偏置 `0.03·cmd_x`；转向系数 0.006/0.010（左）与 0.007/0.0117（右） | 当前通过集对应的参数 |
| 松键 | 幅值 1/s 衰减，右转额外按 0.55 减速相位 | 让摆动腿落地后再回站姿 |
| 电流记录 | `WEBOTS_7KG_MOVE` 时写 `profile7_current.csv`，含逐轴 Iq、目标、实际、接触、模式、轮速指令 | 独立复核电流 |

### `hal_webots/virtual_sbus.c` / `.h`

- 新增演示站立入口 `virtual_sbus_enable_stand_demo()`、`virtual_sbus_nominal_demo()`。
- 新增测试注入 `virtual_sbus_set_move_test()`，按 `WEBOTS_7KG_MOVE` 在 6–10 s 注入单个方向键；注入点与键盘同一路径。
- 无输入时 0.6 s 自动请求一次站立并置 `nominal_demo`；Esc、F、K、模式键等接管即退出演示，且停机后不会自动重新请求。
- 保留原手动 SBUS 行为，未改 HAL 的遥控解码。

### `hal_webots/quadruped_v11_1_config.h`

- 135° 站姿、`STAND_J2/J3`、轮半径 40 mm、`RC_MAX_VEL_X/Y/YAW = 0.12/0.075/0.30`、`TROT_STEP_HEIGHT 0.046` 等仿真专用覆盖，改动时间早于本轮动作调试。

## 3. 世界与模型

- [worlds/el05_7kg_stand.wbt](<../worlds/el05_7kg_stand.wbt>)：交互验收世界。`DEF STAND_LOAD WorldInfo` 把 `gravity` 初值设为 0，由控制器按曲线恢复；`bodyMass 1.48`，继承 `my_controller`，`controllerArgs [ "--profile-7kg" ]`；视角改成地板以上斜视。
- [protos/QuadrupedV11_1.proto](<../protos/QuadrupedV11_1.proto>)：`bodyMass` 默认仍是 1.38 kg，只有 7 kg 世界覆盖为 1.48 kg，所以 [worlds/my_firstwebots.wbt](<../worlds/my_firstwebots.wbt>) 的默认行为不变。
- 质量口径：腿段 5.52 kg + 机身 1.48 kg = 7.00 kg；旧默认世界为 6.90 kg。

## 4. 工具脚本 `tools/`

| 脚本 | 作用 |
|---|---|
| [verify_stand7.py](<../tools/verify_stand7.py>) | 独立定姿实验：固定参考、渐进/直接加载、偏载工况 |
| [observe_interactive7.py](<../tools/observe_interactive7.py>) | 不开键盘、观测真实交互世界的站高、倾角、重力、轮地接触 |
| [verify_motion7.py](<../tools/verify_motion7.py>) | 六向动作验收：7 次独立仿真，判据含站立、姿态、方向、**稳定后位移**、迈步证据、松键停稳、电流、轮速为零 |
| [check_motion7_current.py](<../tools/check_motion7_current.py>) | 逐轴复核 Iq 是否越 1.5 A、是否破 6 A/s、是否驱动轮 |
| [report_motion7.py](<../tools/report_motion7.py>) | 把若干 `summary.json` 汇成方向/高度/余移表 |
| [motion7_progress.py](<../tools/motion7_progress.py>) | 逐秒位移，用来看"摆动"还是"真走" |
| [sweep_w.py](<../tools/sweep_w.py>) | 前进参数扫描器，改参数、重编、跑 W、读稳定后位移 |
| [el05_7kg_main_smoke.py](<../tools/el05_7kg_main_smoke.py>) | 主控冒烟：只验证电流链路有输出，**不**证明站得住 |

`verify_motion7.py` 本轮改过判据：新增 `sustained`，用轨迹最后一帧相对按键瞬间的姿态度量真实位移，避免把步态摆动相位当成行走。阈值：直移净位移 ≥12 mm 且大于串向分量，转向净转角 ≥3°。

## 5. 文档 `docs/`

- [EL05-7kg-24V-电流控制参数计算.md](<EL05-7kg-24V-电流控制参数计算.md>)：静力计算、kτ / 限流 / 增益取值与依据。
- [EL05-7kg-Webots验证.md](<EL05-7kg-Webots验证.md>)：站立验证，含旧世界 96.9 mm 失败与修复后 216.4 mm 对比，并说明启动加载语义。
- [EL05-7kg-动态动作验证.md](<EL05-7kg-动态动作验证.md>)：六向动作口径、当前通过与未通过项、复现命令、逐轴电流表入口。

## 6. 测量数据 `measurements/`

- `stand7_validation/`：独立定姿七组工况。
- `stand7_interactive_before/`、`stand7_interactive_after/`、`stand7_interactive_nominal/`：交互世界站立的失败/首版/修复版。
- `motion7/candidate_E/`、`motion7/staggered_r3/`：早期候选及其部分通过项。
- `motion7/interactive_R6` … `interactive_R10/`：主控制器逐轮七组结果，每目录含 `summary.json`、各键 `physical.csv.gz`、`profile7_current.csv.gz`、`webots.log`。
- `motion7/w_*/`：前进参数扫描的单组结果。

## 7. 当前验收结论（R10，同一二进制）

| 按键 | 松键时位移 | 停稳后位移 | 判定 |
|---|---:|---:|---|
| 无键 | −0.6 mm | −0.6 mm | 通过 |
| `S` 后退 | −30.3 mm | −43.5 mm | 通过 |
| `A` 左移 | 左 28.8 mm | 左 26.5 mm | 通过 |
| `D` 右移 | 右 23.7 mm | 右 31.0 mm | 通过 |
| `Q` 左转 | +7.04° | +6.57° | 通过 |
| `E` 右转 | −5.57° | −7.58° | 通过 |
| `W` 前进 | +23.4 mm | **−3.5 mm** | 不通过（原地摆动） |

前进曾扫 11 组参数（步幅 8/11/14 mm、俯仰偏置 0.03/0.045、抬脚 0.43/0.55/0.60、髋补偿 0.3/0.5/0.6/0.7/0.8），停稳后净前移始终在 0 到 −6 mm；髋补偿 0.3 和 0.8 会反向倒下约 100 mm。

## 8. 没做的事

- 没有修改或烧录任何硬件，也没有启用未标定的电机。
- 没有提交 git：该仓库目前**没有任何 commit**，所以不存在可回退的 git 基线，改动全部是工作区文件。
- 没有验证实机 kτ=0.67 的真实值，也没有模拟 24 V 母线、电流内环和散热。
- 站立的"启动加载"是仿真手段，不代表实机能从趴地自行起立；前进失败也未用工装、外力或姿态重置掩盖。
