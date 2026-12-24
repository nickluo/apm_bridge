# 云台控制修正报告

- 日期：2026-12-16。记录 2026-12-14 至 12-16 完成的云台控制修正。
- 涉及仓库：apm_bridge（桥节点，云台控制）、drone_interceptor（拦截器节点）、betaflight（AirSim 任务脚本）、airsim_tracker（仿真器设置）。
- 读者：熟悉系统、但没有跟进这件事的本组工程师。

**证据等级**（全文通用）：

- 带 `路径:行号` 或提交号的说法，是本次撰稿对当前工作区源码或 git 历史核实过的。路径按仓库相对路径写，行号对应的提交见本节末。
- 标 **［记录］** 的数字和说法来自作者的工作日志（记忆文件）或两份 `RESULTS.md`，本次没有复核原始数据。12-14 的台架脚本、A/B 产物和终批产物都在 `/tmp` 下，已随 12-16 中午的系统重启丢失；12-11 的 rosbag 在未挂载的 U 盘上。
- 找不到出处的说法列在第 10 节。

行号对应的提交：apm_bridge `ef87def`（HEAD，分支 `fx_rocket`）；drone_interceptor `2d610ba`（HEAD，分支 `leso`）；betaflight `cad885e72`（HEAD，分支 `custom_comm`）——其中 `src/test/sitl/airsim_intercept_mission.py` 与根目录 `README.md` 的工作区含另一会话的未提交改动，所引为工作区行号，mission 脚本里相同的函数在 HEAD 中位于其上方 11 行；airsim_tracker `3fc59cf`（HEAD）。四个仓库里本报告点名的文件，除 betaflight 那两个外都没有未提交改动。

## 1. 摘要

- **问题**：真机拦截测试里，云台有跟踪趋势，但目标逐渐漂向画面下方，有时出视野；拦截器飞行方向异常。仿真用同一套参数正常。
- **根因**：真机 C20S 云台是立装（编码器零位时相机沿机体 +Z 朝天）。桥把 MISSION 窗口参数 `pitch_mission_min/max`（语义是"相机相对机身的俯仰"）直接当成关节域边界，没有经安装换算。窗口落在机尾一侧的扇区，AIM 停在窗口之下，MISSION 门控把"目标在画面下方"的修正全部置零。仿真一直按恒等安装配置，同一组数在仿真里恰好是对的，所以仿真不暴露。
- **改了什么**：窗口边界与 AIM 的行程钳制经 `gimbal.mount_rotation` 换算（apm_bridge）；仿真改成与真机同一安装、同一跟踪环（`sitl_parameters.yaml`、`settings.json`）；任务脚本不再调桥和拦截器的参数（betaflight）；删除 `gimbal_nose_up_max_deg`（drone_interceptor）；HORIZON 只受机械行程限制；仿真桥的滚转保护输入改成与真机同一个量。
- **验证**［记录］：真云台台架，修复前 97/97 条向下指令为 0，修复后 `mission_live.py` ALL PASS；仿真 A/B，修复前真机安装臂的目标偏离光轴 18.7–21.2°（偏离 >12° 的时间占 47–58%），修复后 4.4–4.8°（0%）；五场景终批 14/15 命中、15/15 返航；各仓库新增单测并做了变异检验。
- **还剩什么**：修复后没有真机复飞的记录；倒飞附近的滚转保护输入真机未实测；真机的"控制异常"有多条原因，窗口只是其中次要的一条，主因（飞控 AIRMODE 关）另有报告（第 7 节）。

## 2. 背景与现象

### 2.1 条件

真机拦截测试，手持发射器。12-11 两次飞行用的桥与拦截器是 12-08 的提交 `ca32ada` / `09af8ef`［记录］，即本修正之前的代码（apm_bridge `git log` 中 `ca32ada` 是 `81d03e0` 的父提交）。

### 2.2 用户口述 ［记录］

云台有跟踪趋势，但目标逐渐偏向画面下方、有时出视野；拦截器飞行方向明显异常；仿真同套参数正常。用户同时确认的事实：发射架是低头架；云台朝机头方向的机械行程 −110°；图像的"上"朝机尾；`pitch_mission_min/max` 的语义是跟踪中相机相对机身的 FLU 俯仰，不随安装改变含义。

### 2.3 12-11 真机 rosbag 的证据 ［记录］

用桥自己的 `TargetLosEstimator` + `GimbalTrackingController` 在录制数据上离线重放（工具 `gatereplay.cpp`，在 `/tmp`，已丢失）。结果：目标低于光轴超过 1° 的帧里，跟踪回路要求向下的指令**全部**被当时的门控清零——bag 1 为 10/10 帧，bag 2 为 34/34 帧。bag 2 在 MISSION 触发后 t+1.75 s，目标低 13°、回路要 −12°/s，被拒。把窗口换成经安装换算的之后，两架分别是 0 帧和 8 帧（那 8 帧关节已在 −70° 下界，拦得对）。

**但这只是次要因素。** 两架都在 MISSION 触发后 3–3.5 s 内因别的原因丢目标（t+2.98 s / t+3.49 s），没走到仿真里"目标漂到画面下方"的那一段。主因见第 7 节。

## 3. 根因

### 3.1 立装几何

安装矩阵 `gimbal.mount_rotation` 是行主序 3×3，三列依次是编码器零位时相机 X（光轴）、Y（图像左）、Z（图像上）在机体 ROS FLU 里的方向（`include/gimbal.h:218-226`）。真机的值（两个 yaml 相同）：

```
[ 0.0, 0.0, -1.0,
  0.0, 1.0, 0.0,
  1.0, 0.0, 0.0 ]
```

光轴 = 机体 +Z（朝天），图像左 = 机体 +Y，图像上 = 机体 −X（朝机尾）。见 `parameters/custom_link_parameters.yaml:142-144`、`parameters/sitl_parameters.yaml:42-44`。

关节链是 `mount * Ry(−j)`（`include/gimbal_kinematics.h:25-33`，j 为抬头正的俯仰关节角）。代入后光轴在机体系是 `(−sin j, 0, cos j)`，所以**光轴高出机头的仰角 = j + 90°**。云台 IMU 俯仰 `cam_angle[1]` 报的就是这个仰角（加机身仰角），与安装无关；编码器 `mtr_angle[0]` 报的是关节。

### 3.2 修复前的代码路径

修复前（`81d03e0` 之前的 `src/gimbal.cpp`，`git show 81d03e0 -- src/gimbal.cpp` 可见）：

- `missionJointMinDeg()` = `max(90 − pitch_mission_max, pitch.min_deg)`，`missionJointMaxDeg()` = `min(90 − pitch_mission_min, pitch.max_deg)`。min=−20 / max=70 直接得到关节域 **[20°, 110°]**。
- 立装下这对应光轴仰角 **110°…200°**：从过顶 20° 到机尾下方 20°，整个窗口在机尾一侧的扇区，机头前方一点都没有。
- `aimTargetDegrees()` 把 AIM 期望钳到 `constrain(90 − pitch_aim)` = 80°（仰角域，伺服比较的也是仰角，这一步是对的）。落到关节上是 **−10°**，在窗口下界 20° 之下。
- MISSION 门控在 `updateMissionControl()`：`angle <= limit_lo && speed < 0 → speed = 0`（现在仍是这段，`src/gimbal.cpp:1149-1154`）。关节 −10° ≤ 20° 成立，所以凡是让相机向下（关节减小）的速率指令都被置零。目标在画面下方 → 需要向下修正 → 被拦。
- 向上的修正（关节增大，朝机尾）放行。放行之后相机只能回到关节 20°（仰角 110°），回不到机头前方——是单向的。相机每次跟着上方的目标走一点，目标就在画面里往下掉一点，最后出视野。

| 量（真机立装，pitch_aim 10，窗口 −20/70） | 修复前 | 修复后 |
|---|---|---|
| 窗口的关节域边界 | [20°, 110°]（仰角 110°…200°，机尾侧） | [−70°, 20°]（仰角 20°…110°） |
| AIM 关节 | −10°，在窗口外 | −10°，在窗口内 |
| 目标在画面下方 | 向下指令置零 | 放行，直到关节 −70° |

表中"修复后"一列由当前源码算出：`missionJointMinDeg()` = `max(−(−90+70) − 90, −110)` = −70，`missionJointMaxDeg()` = `min(−(−90−20) − 90, 110)` = 20（`src/gimbal.cpp:173-185`）。`test/gimbal_mount_window_test.py:48-58` 钉住了这组数。

### 3.3 为什么仿真正常

仿真桥的 `sitl_parameters.yaml` 在 `81d03e0` 之前没有 `mount_rotation` 键（默认单位阵，`src/gimbal.cpp:281-282`），仿真器里相机也确实沿机头装（`settings.json` 相机 `"Pitch": 0`）。恒等安装下 δ = 0，关节域 [20°, 110°] 就是仰角 20°…110°——"机头上方 20° 到过顶 20°"，正是想要的窗口。所以同一个 bug 在仿真里不成立。

### 3.4 复现证据 ［记录］

- **真云台**（桌面立装，`/dev/ttyUSB0`，真节点 + 假飞控，现 yaml）：AIM 80° 对应关节 −10.7°；目标在上方 5°，跟到 85.3°；目标在下方 10° / 20°（都在画面内），俯仰指令 **33/33、32/32 为 0**；回头再给上方 65°，仍 32/32 为 0。合计 97/97（`test/gimbal_mount_window_test.py:10` 与 `test/gimbal_bench/README.md:38-39` 也写了这个数）。
- **仿真**（`--gimbal-mount identity` 对默认的真机安装，验收场景各 5 架）：两臂都 5/5 命中（撞前最近距中位 0.28 对 0.38 m），但视线仰角下沉 14° 时，目标偏离光轴最大 **4.5–5.1° 对 18.7–21.2°**（半视场 24.4°），偏离 >12° 的时间占比 **0% 对 47–58%**。机理复现了，但仿真里不丢目标。

## 4. 修正内容

按模块分。"原来 → 现在"都对应 `git show 81d03e0` / `ef87def` / `42ccf1d` / `fe65d7bfd` 的 diff。

### 4.1 apm_bridge：窗口边界与 AIM 的安装换算（第一轮，`81d03e0`）

| 项 | 原来 | 现在 | 为什么 |
|---|---|---|---|
| 安装换算 | 只有位姿融合用 `mount` | 新增 `mountBoresightElevationDeg()` = `atan2(M[2][0], M[0][0])`（恒等 0°，立装 90°）、`boresightElevationDeg(j) = j + δ`、`pitchJointForRosPitch(p) = −p − δ`。`src/gimbal.cpp:135-151` | 关节角与"相机相对机身的 FLU 俯仰"只差一个由安装决定的常数 δ |
| 窗口边界 | `[90−max, 90−min] ∩ 行程` | `[pitchJointForRosPitch(−90+max), pitchJointForRosPitch(−90+min)] ∩ 行程`。`src/gimbal.cpp:173-185` | 窗口语义是相机相对机身的俯仰，边界要换算到关节域再门控 |
| AIM 行程钳制 | `constrain(90 − pitch_aim)` 直接当关节 | 期望换算到关节、钳制、再换回仰角。`src/gimbal.cpp:153-171` | 行程是关节域的量 |
| 安装校验 | 只查正交、右手性 | 另查俯仰轴（mount 第二列 = 相机图像左）必须沿机体 +Y（10° 内），否则拒绝启动。`src/gimbal.cpp:51-54, 315-329` | 线性关系的前提；相机绕光轴翻装 180° 时符号会反 |
| `constrainMissionOrientation` | 带 `mission_window` 开关，在姿态层钳窗口 | 去掉该参数，只钳机械行程；窗口由关节域速率门控执行（真机与 AirSim 同语义）。`src/gimbal.cpp:187-214` | 那是个死分支 |
| `gimbal.mount_rotation` 注释 | "FRD 体坐标系" | ROS FLU 语义，三列含义写明。`include/gimbal.h:218-226`、`include/gimbal_kinematics.h:22-24` | 旧注释的坐标系是错的，照它写会得到反号矩阵 |
| `sitl_parameters.yaml` | 无 mount（恒等）、行程 ±120、600°/s² | 真机 mount、行程 ±110。`parameters/sitl_parameters.yaml:33-46` | 仿真云台只有真机安装这一种 |

真机 yaml `custom_link_parameters.yaml` 的云台数值没有改（mount、行程、窗口、`pitch_aim` 都不变），只改了注释并显式写出 `tracking_rate_feedforward: 1.0`（与节点默认相同）。

### 4.2 第二轮：用户的五条决定（12-14 晚）

1. **任务脚本不再调参**（betaflight `fe65d7bfd`）。`airsim_intercept_mission.py` 不再改 apm_bridge / drone_interceptor 的参数；参数只由 `apm_bridge/parameters/sitl_parameters.yaml` 和 `drone_interceptor/config/relative_imm_ukf_params.yaml` 决定。
   - 拦截器侧只写仿真环境值：相机三项、`imu_bias` = 0、`controller.v_des`（`--guidance-speed`）、`estimation.w_guess` / `freeze_width`、LESO 后端的 `leso.aim_drop_m` 与 `leso.debug_topic`、悬停交接的 `controller.standing_start`。见 `apply_interceptor_profile()`（`src/test/sitl/airsim_intercept_mission.py:162-225`，工作区行号）。
   - 桥侧只写仿真相机三项。见 `apply_bridge_profile()`（`:323-339`）。
   - `--param 键=值` 先应用，环境值不覆盖它（`apply_param_overrides()`，`:253-303`）。
   - 删除的选项：`--climb-speed`、`--turn-cap-factor`、`--max-tilt`、`--terminal-floor`、`--rate-control-attenuation`、`--target-width`、`--guidance-backend`，以及第一轮临加的 `--gimbal-mount`（当前工作区 grep 不到这些名字）。`airsim_intercept_mission.yaml` 去掉 `climb_speed` / `turn_cap_factor` / `rate_control_attenuation` 三个键；`airsim_scenario_batch.py` 不再传 `--guidance-backend leso`。
   - `--pitch-aim` 只留给空中交接，发射架几何改从桥 yaml 读 `gimbal.pitch_aim`（`bridge_gimbal_pitch_aim()`，`:313-320`）。
2. **`settings.json` 相机立装**（airsim_tracker `6d74819`，12-15 10:54）。`airsim_settings.json:50` 的相机安装 `"Pitch": 0` → `"Pitch": 90`（光轴沿机体 +Z、图像上朝机尾）。`Gimbal` 段里的 `"Pitch": 0.0`（`:46`）是旧 Stabilization 模型的初始保持角，不是安装方向，没动。live 文件 `~/Documents/AirSim/settings.json:50` 已是 90，原文件备份在 `~/Documents/AirSim/settings_before_upright_mount_20261214.json`，与仓库副本只差这一行（本次 diff 核实）。提交说明写的是"相机内参注释"，没提安装改动。
3. **仿真桥跟踪环对齐真机**。`sitl_parameters.yaml` 的 `tracking_max_rate` 150 → 600 °/s、`tracking_max_accel` 600 → 900 °/s²、`tracking_rate_feedforward` 显式 1.0（`:62-66`），与 `custom_link_parameters.yaml:162-166` 相同；此前任务脚本的发射架剖面还叠一层 140 °/s、无前馈。`test/gimbal_mount_window_test.py:77-89` 钉住两份 yaml 的跟踪参数相等。
4. **整体删除 `gimbal_nose_up_max_deg`**（drone_interceptor `42ccf1d`）。控制器成员、setter、钳制（`src/advanced_hybrid_controller.h:1052-1056` 处现在是"无限幅"的说明）、节点声明与传参、三份 yaml、Python 原型里的同名限制全部删除。它按"恒等安装、上行程 +40°"来的 35° 静态限幅对立装没有意义；真正约束抬头的是视线视野限制（`:1058-1069`）和桥的 MISSION 窗口。当前仓库里 `nose_up` 只剩两处注释。
5. **HORIZON 只受机械行程限制**（`81d03e0`）。C20S 分支把 `pitch_hold` 钳到 `[pitch_travel_min + δ + 机身仰角, pitch_travel_max + δ + 机身仰角]`；编码器已在限位而期望更靠外时改为保持。`src/gimbal.cpp:812-846`。此前 C20S 的 HORIZON 分支没有任何行程处理，期望够不着时云台一直顶在行程门上。

### 4.3 评审后的补修（12-14，与第一轮同一批提交）

- **+Y 轴校验**与**空交集按容差拒绝**（`src/gimbal.cpp:315-341`）。交集退化成一点时 `lo == hi` 会让门控条件 `limit_lo < limit_hi` 恒假，窗口被静默关闭；判空用 1e-6° 容差，因为换算里 `atan2×180/π` 会差 1e-14。
- **AIM 改用 `turnToward()`**（`src/gimbal.cpp:543-556, 712`）。`cam_angle` 在 ±180° 回绕，相机过顶超过 90° 后读数变负，按原差算出的"继续向上"被行程门置零，相机停在过顶位置回不来。`turnToward()` 在两个候选方向里取既在行程内又短的那个。HORIZON 停在过顶位置时也走它，改发速率指令（`:836-845`）。第一版只在原差 >180° 时回绕，停在上行程门内侧、原差不足半圈但穿出限位时会卡死。
- **串口闭环测试的位置**：三个新测试放在 `airsimBackend()` 之后，不改 `airsimTransitionRates` 的前置时序（`test/gimbal_interface_test.cpp:2167-2176`）；`aimAngleWrap` 的速率上限设成 140 °/s（`:831`）。
- **任务脚本**：`bridge_gimbal_pitch_aim` 对 `ros_ws` 做 `expanduser`（`airsim_intercept_mission.py:317`）；参数准备拆成 `prepare_interceptor_profile()`（`:228-239`）/ `prepare_bridge_profile()`（`:242-250`），顺序是 `--param` 先、仿真值后。
- **drone_interceptor 跨仓库守卫** `mission_profile()`（`test/leso_params_consistency_test.py:218-223`，读法在 `mission_writes()`，`:138-215`）：AST 解析任务脚本里对参数树的所有写入形式（下标写、别名、`setdefault` 链、`.update(...)`、变量键的 `put()`、重绑定、`+=`、`.pop()`），并核对每个键只写一次。只读常量的旧读法会漏掉全部运行期写法。允许写的键集合在 `:386-394`。

### 4.4 仿真桥的滚转保护输入（`src/airsim_gimbal.cpp`，`81d03e0`）

原来 AIM / HORIZON 的单轴滚转保护吃的是相机姿态的 ZYX 欧拉滚转：光轴在世界天顶 ±10° 内被放大（坡度 28–33° 就过 75° 门限），过顶后折叠成 180°。相机在天顶附近时任务结束交给 HORIZON，会误触发保护、停着不回平，而真机回平。现在所有模式都用 `atan2(R[2][1], hypot(R[0][1], R[1][1]))`——云台俯仰轴（相机图像左方向）相对水平面的倾角，与真机 `cam_angle[0]` 同一个量（`src/airsim_gimbal.cpp:255-267`）。MISSION 的滚转轴随动（多轴机型）仍用 `missionBank`（`:254, 282`）。

这个保护是一个**带**：倾角 >75° 进入、<70° 退出（`roll_hold_enter` / `roll_hold_exit`，两个 yaml 都是 75 / 70），平飞时相当于载机坡度约 75–110°；过了 110°（接近倒飞，俯仰轴回到水平附近）HORIZON 会重新回平。`include/gimbal.h:203-212` 的注释已按这个语义改写。

## 5. 验证

### 5.1 真云台台架 ［记录］

条件：C20S（fw38），桌面立装，底座水平，行程 −110，`/dev/ttyUSB0` 直连，真节点 + 假飞控（TCP）+ 闭环 LOS 仿真。

| 项 | 修复前二进制 | 修复后二进制 |
|---|---|---|
| `mission_live.py`（AIM → MISSION → 目标上方 → 目标逐级下移 → LOS 停发 → 回 AIM） | 跟上方的 88° 之后，下面四个目标全不动（停在 88.15°），4 项 FAIL | ALL PASS，每个目标收敛到 0.02° 内 |
| 向下指令采样 | 97/97 为 0（第 3.4 节） | — |
| HORIZON（假飞控报空中）：低头 48° / 抬头 10° / 水平 → 回平 | — | 0.3 / −0.2 / 0.1° |
| HORIZON：抬头 40 / 60 / 80° → 钳到 +20 / +40 / +60° | — | 实停 20.5 / 39.5 / 60.7°；10 项全过 |

工具：`test/gimbal_bench/mission_live.py`（`9c51e08` 修好：24 字节 0x10 帧、armed 先于 mission、立装目标台阶、`--port/--binary/--set`；场景定义 `:8-16`），说明在 `test/gimbal_bench/README.md:24-41`。HORIZON 台架脚本在 `/tmp`，未进仓库。

局限：底座是水平的，只覆盖"机身水平"这一种姿态下的 MISSION；HORIZON 那组用假飞控姿态，与底座物理姿态不一致，钳位落点要按编码器域的物理位置算。

### 5.2 仿真 ［记录］

| 批 | 规模与口径 | 命中 | 接近段目标偏离光轴 | 撞前脱靶 |
|---|---|---|---|---|
| 修复前 A/B：`--gimbal-mount identity` 对真机安装 | 验收场景，各 5 架 | 5/5 对 5/5 | 最大 4.5–5.1° 对 18.7–21.2°；>12° 占比 0% 对 47–58% | 中位 0.28 对 0.38 m |
| 修复后 A/B，同场景 | 各 5 架 | 5/5 对 5/5 | 两臂最大 4.4–4.8°；>12° 占比 0% | 0.14 / 0.19 / 0.21 m 对 0.12 / 0.17 / 0.20 m |
| 五项合在一起 | 验收 10 架，同一 UE 实例 | 10/10 | 中位 1.0–1.2°、最大 3.0–3.9°（>5 m） | 0.13 / 0.19 / 0.21 m（中位 / p90 / 最大） |
| 终批：五场景 × 3 | 15 架 | **14/15** | 中位 1.5–4.2°、最大 ≤9.2°、>12° 占比 0%（另四场景） | 见下 |

终批按场景：验收 3/3（撞前脱靶中位 / 最大 0.13 / 0.15 m）、卡扣 3/3（0.20 / 0.29 m，60 m/s）、快速无锁 3/3（0.16 / 0.16 m）、用户场景 3/3（0.21 / 0.34 m）、悬停交接 2/3（0.31 m；另一架触发后 3.7 s 丢目标，是已知的跟踪器重初始化问题，全程保护输入最大 37°，与保护改动无关）。返航 15/15。修复后真机安装臂的光轴相对机头仰角从 80° 跟到 14–26°，即关节从 −10° 走到约 −70°——窗口下界附近。

12-15 重建节点后又飞 3 架（`v_des` 20）：3/3 命中，撞前脱靶中位 0.09 m，接近段目标偏离最大 3.8–4.2°。

产物目录 `/tmp/bf_scenarios/gm_20261214_final4/`、`final5/` 已不存在，以上数字无法重算。

局限：仿真只在"窗口把向下修正拦掉"这一机理上复现了真机，没有复现真机的丢目标（主因不在云台，见第 7 节）。`test/airsim_gimbal_flight.py` 的 HORIZON 段跑不通：任务结束时桥会请求 MANUAL，纯 ROS 的 OFFBOARD 飞行器随即掉 OFFBOARD；飞行中的 HORIZON 只能靠任务批次（任务结束 → HORIZON）验证，终批 15 架每架任务结束后都进了一次 HORIZON、零保护事件。

### 5.3 单元测试与变异检验

测试代码的存在与位置是本次核实的；"通过"是［记录］（本次按约束没有跑任何测试）。

| 仓库 | 测试 | 覆盖 | 位置 |
|---|---|---|---|
| apm_bridge | `gimbal_interface_test`（手写 runner，非 gtest） | `mountRotation()` 第 4–6 段：仰角 = 关节 + 90、+Y 校验的 5 个坏矩阵、两种安装下窗口 [20,110] 对 [−70,20]、AIM 关节 80 对 −10、行程钳制在关节域、窗口与行程不相交拒绝（含反号矩阵的 [110,110] 空集） | `test/gimbal_interface_test.cpp:409-523` |
| | | `missionPitchWindow()`：恒等与立装两种安装下同一组 LOS 输入得到同样的门控（下界拦外放内、上界同） | `:744-804` |
| | | `aimAngleWrap()`：3 个回绕用例（过顶卡死、短向穿出行程、上行程门死角） | `:806-877` |
| | | `horizonTravelLimit()`：10 个用例（行程钳制、限位保持、过顶绕行） | `:879-949` |
| | | `airsimBackend()` 立装段：AIM 仍是机身相对姿态、立装下 MISSION 把 AIM 线下方的目标居中、窗口上界停在关节 20°、HORIZON 过顶回平 → 80° 倾角保持 → 60° 重新回平、MISSION 带目标时 0° / 85° / 65° 倾角的跟踪 / 保持 / 跟踪 | `:1608-1770` |
| | `gimbal_mount_window_test.py`（新，`ef87def`） | 3 项：真机窗口是机头前扇区且 AIM 关节在窗内；仿真与真机的安装 / 行程 / 窗口 / `pitch_aim` 相同；两份 yaml 跟踪环相同（600 / 900 / 1.0） | `test/gimbal_mount_window_test.py:48, 61, 77`；ctest 注册 `CMakeLists.txt:170` |
| | `airsim_gimbal_flight.py` | AIM 期望经安装换算、MISSION 速率判据跟随 `tracking_max_rate`、首个请求等桥链路 | `test/airsim_gimbal_flight.py:341, 394-410, 581-592` |
| drone_interceptor | `controller_thrust_test` | 改为断言"不再静态限幅"：目标在光轴后方时参考保留 65° 抬头 | `test/controller_thrust_test.cpp:132-155` |
| | `controller_rail_exit_test` | 删 nose-up cap 后黄金表逐位不变；`v_pn_ref` 构造钳制一段 | `test/controller_rail_exit_test.cpp` |
| | `leso_params_consistency_test.py` | 15 项。其中 `test_profile_matches_airsim_mission`（任务脚本只写那几个仿真值、每键一次）与 `test_mission_profile_guard_sees_every_write_form`（11 种注入写法全部被抓） | `test/leso_params_consistency_test.py:404-483` |
| betaflight | `airsim_intercept_mission_unittest.py` | `test_bridge_profile_leaves_the_gimbal_to_the_yaml`（桥的 gimbal 段原样不动、已删选项 exit 2）、`test_start_ros_prepares_the_profiles_in_the_guarded_order` | 工作区 `:1110`, `:1236` |

记录里的通过数：桥 19 项全过（`gimbal_interface_test` 约 66–75 s，ctest 超时已从 60 s 调到 180 s，`CMakeLists.txt:188`）；ctest 云台相关 8 项全过；跨仓库守卫 15/15；任务脚本单测 160/160；场景批处理 44/44。本次数了 betaflight 两个测试文件的用例数：HEAD 分别是 170 和 57，工作区（含另一会话的未提交改动）是 182 和 60——比记录里的 160 / 44 多，是 12-15 之后新增的用例（手持发射器场景等）。

变异检验［记录］：

- 桥：改回旧窗口公式，三个用例各自报错；去掉回绕块，回绕用例报错；`turnToward`、+Y 校验、空交集、HORIZON 绕行、容差 5 处逻辑分别改坏，对应测试各自报错；滚转保护的四个变异（无保护 / 旧代码 / 仅 MISSION 旧 / 仅 HORIZON 旧）各自被对应断言抓到。评审前的第一版"精确相等判空"被新单测当场抓到。
- drone_interceptor：去掉 `v_pn_ref` 构造钳制，栽在"成员被钳"那条断言上。
- 评审本身：7 个维度 29 条、连带损坏排查 43 条，记录称全部经复核确认。

### 5.4 验证的局限（汇总）

- 真机：修复后没有飞行记录（第 6 节）。
- 台架：只覆盖机身水平下的 MISSION 与 HORIZON；HORIZON 的机身姿态来自假飞控。
- 仿真：复现的是窗口机理，不是真机的飞行异常。
- 原始产物：台架脚本（HORIZON 那组）、A/B 与终批的飞行数据都已丢失，只剩记录里的数字。

## 6. 遗留、风险与注意事项

1. **修复后真机没有复飞记录。** 原始记录里没有；12-11 的两架是修复前的代码。
2. **倒飞附近（俯仰轴倾角 > 90°）`cam_angle[0]` 的真机读数没有实测。** 台架只读到 ±31° 和底座水平时的过顶读数。仿真桥按"带"实现（75 进 / 70 出），真机过了 90° 是否同样回落要倾过底座读一次。
3. **部署时节点与 yaml 一起换。** 旧 yaml 残留 `gimbal_nose_up_max_deg` 不影响拦截器启动（记录：隔离域 97 里新节点带旧键正常 "node ready"），但限幅照样没了。桥这边旧 yaml 若没有 `mount_rotation`，节点按恒等安装运行，窗口又回到错的扇区——桥的 yaml 必须换。
4. **不要用 Python pty 中继接在节点和真云台之间。** 中继会周期性卡顿 70–125 ms，AIM 环（增益 8/s）在延迟反馈下 2 s 内发散到 ±600°/s，把相机甩过顶到关节 +117.6°。直连串口时 AIM 50 s 内稳定在 ±0.03°。AIM 环对反馈延迟的余量约 100 ms。
5. **悬停交接的 AIM 自动标定仍会重启桥改 `gimbal.pitch_aim`**，是任务脚本唯一还写的桥参数。用户 12-15 决定保留。
6. **真机跟踪器不是 `drone_tracker` 包。** `include/target_los.h:18-24` 的注释已改；`drone_tracker/parameters/balloon_tracker_params.yaml` 与真机无关。
7. **编码器相对云台 IMU 自稳基准的偏差随角度变**（`cam − (90 + 关节)`：水平 +6.5°，20–70° 为 +5…+7.4°，80° 为 +1…+2°，110° +3.4°；往返重复性 ≤0.5°）。它决定真机 `/fpv/gimbal` 在任务段有没有约 5° 的仰角偏差。用户 12-15：可以不是常数，不影响控制——不列为遗留。
8. **任务脚本在批次飞行时不要改**（每飞一架重新读一次）。
9. **仿真批次的分析口径**：`joint_trace.py` 的窗口包含撞球后的翻滚段，会看到"光轴升到 99–127°""目标偏离 20°"，都发生在命中之后；接近段用 `trajectory.csv` 的 `stage == mission` 且距离 > 5 m。
10. **真机相机 FOV**：12-11 的 bag 推出真机焦距约 2000 px（水平 51°），桥和拦截器载具 yaml 写的是 71.51°。用户 12-15 说明会按镜头自己改，不在本报告范围；这里只提醒它同样只在真机出现。

## 7. 与其他修正的关系

真机的"控制异常"有多条原因。云台窗口是其中一条，而且在 12-11 那两架里是次要的。

### 7.1 主因：飞控 AIRMODE 关导致 I 项被清零

报告：`/home/nick/workspace/intercept_sim_test_20261216/RESULTS.md`。

真机 Betaflight dump 里是 `feature -AIRMODE`，摇杆油门最低。OFFBOARD 与返航期间 I 项每个 PID 循环被清零，混控权限 ×(0.5 + 油门)。真机有约 4–5% 的偏航配平需求，纯 P 只能靠 25–35°/s 的恒定速率误差扛——这就是 rosbag 里"指令 0.12–0.13 rad/s、实测机体偏航率 0.52–0.57 rad/s、方向还常相反、3 s 内航向转了 113–118°"的来源，接着是姿态抖动和丢目标。仿真闭环：补上真机偏航增益和一个偏航扰动后，AIRMODE 关 + 旧固件 0/4 命中（偏航率误差 +60.3 / +32.5 °/s），任一环修掉即 4/4。修复要两样都有：固件改动（`cad885e72`，主机接管期间按 airmode 处理）和 `feature AIRMODE`（固件改动不覆盖主机放手后的返航段）。仿真默认剖面 `i_yaw = 0`、电机对称，所以看不出这类问题。［记录］

### 7.2 偏航上限

报告：`/home/nick/workspace/intercept_sim_test_20261216_yawcap/RESULTS.md`。`controller.max_yaw_rate` 0.15 / 0.3 / 0.5 rad/s 三场景 24/24 命中，脱靶差别在架间散布内；加大上限只让机头转得更快更忙。与云台的关系：光轴误差的峰值来自压坡机动（单轴云台不补偿滚转），与偏航上限无关。注意 `42ccf1d` 把这个值改成了 0.5（手动测试值），同日 `2d610ba` 改回 0.15（当前 `config/relative_imm_ukf_params.yaml:317`）。

### 7.3 其他

发射时气球在画面上方是手持发射器的固有情况，不是瞄准失误；真机相机 FOV 与 yaml 不符（第 6 节第 10 条）。这两条都不在本报告的修正范围内。

## 8. 部署与复验办法

### 8.1 真机部署

1. apm_bridge 部署 `ef87def` 或更新的节点，并一起换 `parameters/custom_link_parameters.yaml`（本次数值未变，但注释与 `tracking_rate_feedforward` 变了；若真机上跑的 yaml 比 `e13fc44` 还旧、没有 `mount_rotation`，必须换）。
2. drone_interceptor 部署 `2d610ba` 或更新的节点，并一起换 `config/relative_imm_ukf_params.yaml`（删除 `gimbal_nose_up_max_deg`，`max_yaw_rate` 回到 0.15）。
3. 启动后确认桥日志里没有 `gimbal.mount_rotation: the pitch axis ... must point along the body +Y axis` 和 `Gimbal MISSION pitch window does not intersect mechanical travel` 这两条拒绝启动的报错（`src/gimbal.cpp:325-328, 341`）。
4. 回中完成后进 AIM，相机应上仰 80°，编码器约 −10°（`custom_link_parameters.yaml:136-138` 的实测对应关系：80° ↔ −10°）。

### 8.2 复验

- **台架（部署前的门）**：`ROS_DOMAIN_ID=<id> python3 test/gimbal_bench/mission_live.py`，云台直连 `/dev/ttyUSB0`（`--port` / `--binary` / `--set` 可覆盖）。期望 `ALL PASS`。修复前的二进制在目标下移的四级上全部 FAIL（`test/gimbal_bench/README.md:38-41`）。注意 armed 必须先于 mission；节点直连串口，中间不要接中继。
- **单元测试**：apm_bridge 的 `gimbal_interface_test`、`gimbal_mount_window_test`（ctest 名 `gimbal_mount_window_test`）；drone_interceptor 的 `cd test && python3 -m unittest leso_params_consistency_test`；betaflight 的 `airsim_intercept_mission_unittest.py`。跨仓库守卫需要 betaflight 的任务脚本在 drone_interceptor 旁边（`test/leso_params_consistency_test.py:32-33`）。
- **仿真**：确认 `airsim_settings.json:50` 是 `"Pitch": 90`，桥 yaml 是安装版（符号链接安装，改了下一架即生效［记录］），跑一遍五场景批次，看接近段目标偏离（`trajectory.csv` 的 `camera_error_deg`，只取 `stage == mission` 且距离 > 5 m）和任务结束后的 HORIZON 是否回平。
- **真机飞行**：目前没有。首次外场按第 7.1 节先确认 `feature AIRMODE`，否则云台修好了偏航仍不跟踪。

## 9. 变更清单

| 仓库（分支） | 提交 | 时间 | 文件 | 内容 |
|---|---|---|---|---|
| apm_bridge（`fx_rocket`） | `81d03e0` | 12-16 10:04 | `src/gimbal.cpp`、`include/gimbal.h`、`include/gimbal_kinematics.h`、`src/airsim_gimbal.cpp`、`include/target_los.h`、`parameters/sitl_parameters.yaml`、`parameters/custom_link_parameters.yaml`、`README.md` | 4.1 全部、4.2 第 1（yaml 侧）/ 3 / 5 项、4.3 的 +Y 校验 / 空交集 / `turnToward`、4.4。**同一提交还含 `landed.airborne_altitude` 0.5 → 2.5 m（`custom_link_parameters.yaml:102`，手持发射的落地判定），不属于本修正** |
| | `9c51e08` | 12-16 10:05 | `test/gimbal_bench/mission_live.py`、`test/gimbal_bench/README.md` | 台架工具 |
| | `ef87def` | 12-16 10:05 | `test/gimbal_interface_test.cpp`、`test/gimbal_mount_window_test.py`（新）、`test/airsim_gimbal_flight.py`、`CMakeLists.txt`、`test/target_los_test.cpp` | 测试；`gimbal_interface_test` 超时 60 → 180 s。同提交的 `test/landed_state_test.cpp`、`test/sitl_bridge_test.py` 改动属于落地判定那件事 |
| drone_interceptor（`leso`） | `42ccf1d` | 12-16 10:05 | `src/advanced_hybrid_controller.h`、`src/interceptor_node_relative_imm_ukf.cpp`、`config/relative_imm_ukf_params.yaml`、`config/harness_params.yaml`、`config/bench_rig_params.yaml`、`test/controller_thrust_test.cpp`、`test/controller_gimbal_window_test.cpp`、`test/controller_rail_exit_test.cpp`、`test/leso_params_consistency_test.py`、`AGENTS.md`、`doc/leso_dev_plan.md`、`prototype/sim_test_relative_imm_ukf.py`、`test/bench_mission_runbook.md` | 删 `gimbal_nose_up_max_deg`；跨仓库守卫；yaml 注释改为"任务脚本不再写入"。**同一提交还含 `v_pn_ref` 构造钳制（`src/advanced_hybrid_controller.h:374`，用户 12-15 的另一条要求）和 `max_yaw_rate` 0.15 → 0.5** |
| | `2d610ba` | 12-16 13:03 | `config/relative_imm_ukf_params.yaml` | `max_yaw_rate` 改回 0.15 |
| betaflight（`custom_comm`） | `fe65d7bfd` | 12-15 13:25 | `src/test/sitl/airsim_intercept_mission.py`、`airsim_intercept_mission.yaml`、`airsim_intercept_mission_unittest.py`、`airsim_scenario_batch.py`、`airsim_scenario_batch_unittest.py`、`airsim_launcher.py`、`README.md` | 任务脚本不再调参（4.2 第 1 项、4.3 任务脚本部分）。README 对应段落：工作区 `README.md:312-326`、`:777-782` |
| airsim_tracker | `6d74819` | 12-15 10:54 | `airsim_settings.json:50` | 相机 `"Pitch": 90` |

betaflight 工作区里另一会话的未提交改动（任务脚本的 `--fc-cli`、手持发射器模型）与本修正无关，未列入。

## 10. 未核实清单与记录出入

**未能在仓库或现存文件里核实的说法**（全部只有记录）：

1. 第 2.3 节 rosbag 重放的全部数字（10/10、34/34、0 和 8、t+1.75 s），工具 `gatereplay.cpp` 与 bag 都不在。
2. 第 3.4、5.1 节真云台台架的全部数字（33/33、32/32、−10.7°、85.3°、88.15°、HORIZON 10 项的读数）；`mission_live.py` 的 ALL PASS / 4 项 FAIL 结果。HORIZON 台架脚本 `b3_horizon_bench.py` 不在仓库里。
3. 第 5.2 节仿真 A/B、10 架、终批 15 架、12-15 回归 3 架的全部数字；产物目录已不存在。
4. 第 5.3 节所有测试的"通过"与变异检验结果。
5. `settings.json` 改 Pitch 90 后"实测静止位姿与桥的安装矩阵差 0.0°"。
6. 记录里的 "ctest 云台相关 8 项" 是哪 8 项：`CMakeLists.txt` 里名字带 gimbal 的 ctest 有 `gimbal_tracking_test`、`gimbal_node_test`、`gimbal_protocol_test`、`gimbal_mount_window_test`、`gimbal_interface_test`、`gimbal_world_orientation_test`（需 `APM_BRIDGE_AIRSIM`）、`gimbal_airsim_live_test`（需 `APM_BRIDGE_AIRSIM_LIVE_TEST`），加上 `target_los_test`、`camera_intrinsics_test` 等，凑法对不上一个确定的 8。
7. 记录说修复后"光轴相对机头仰角从 80° 跟到 14–26°，即关节 −69…−76°"——按 j = 仰角 − 90° 算，14–26° 对应 −76…−64°，与记录的 −69…−76° 对不上，无法判断哪个对。

**原始记录与仓库不一致或已过时之处**：

1. 记录通篇写"已实现、未提交"：实际已于 12-16 10:04–10:05 提交（apm_bridge 三个、drone_interceptor 一个），betaflight 与 airsim_tracker 的部分 12-15 就提交了。
2. 记录说任务脚本单测 160/160、场景批处理 44/44：HEAD 现在是 170 和 57 个用例（工作区 182 和 60），记录的数字是 12-15 当时的。
3. 记录说"接口测试约 66 s"：`CMakeLists.txt:185-187` 的注释写约 75 s。
4. 记录把 `gimbal_mount_window_test.py` 描述为"钉住两个 YAML 的窗口一致"：实际是 3 项，还钉住跟踪环参数。
5. 记录第二轮第 1 条写 `--pitch-aim` "只留给空中交接"、`bridge_gimbal_pitch_aim` 读 yaml：与仓库一致；但记录没提 `42ccf1d` 同时改了 `max_yaw_rate`（后由 `2d610ba` 改回）和加了 `v_pn_ref` 构造钳制，看提交时容易误以为都属于云台修正。
6. 记录写"滚转保护是个带（进 75°、出 70°；平飞时相当于坡度 75–110°）"：`custom_link_parameters.yaml:194-195` 的注释写"平飞时约坡度 75~105°"——75~105° 是两侧的进入门限，75–110° 是含迟滞的退出边界，两种说法都对但口径不同。
7. 记录 `c20s-gimbal-sign-conventions.md` 写 `aimAngleWrap` 等"三个串口闭环测试"是 12-14 新增：仓库里它们在 `ef87def` 进来，而 `81d03e0`（源码修正）不带任何测试改动。

记录里有一条本次特意去核了、结果属实的："`aimAngleWrap` 把速率上限从默认 30°/s 设成 140°/s"——节点默认 `max_rate_dps = 30.0` 在 `include/gimbal_tracking.h:37`，测试里显式设 140 在 `test/gimbal_interface_test.cpp:831`。
