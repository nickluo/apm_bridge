# C20S/C40D/C200T 云台台架判别探针

换机型/换固件后复验协议符号约定用。方法论文档见 `doc/gimbal_protocol_verified.md` 附录 C。
依赖：`/usr/bin/python3 -m pip install pyserial`（系统 python3）。

| 脚本 | 用途 |
|---|---|
| `probe_angle_domain.py` | LOCK+角度 ±10° 阶跃：姿态域符号、姿态↔编码器关系 |
| `probe_rate_fpv_domain.py` | 真实角速度 ±30°/s + FPV+角度 ±20°：速率命令域、FPV 相对角域 |
| `probe_direction_ab.py` | A/B 两段 ±30° 摆动：肉眼判别 cam+/op+ 的绝对抬头/低头方向 |
| `probe_manual_log.py <out.tsv>` | 60s 全遥测 50Hz 记录器：手动滚转/偏航激励后离线判符号 |
| `probe_go_zero.py` | go_zero 回中位行为（实测 C20S fw38: 完全无效，不回中不干扰） |
| `probe_fpv_to_lock.py` | FPV+角度0(fl_sens=15)→LOCK+速率 转换：回中原语与模式切换连续性 |
| `probe_aim_after_home.py` | 复刻节点 home_on_connect+AIM 速率律：回中后 AIM 收敛性 |

用法示例：
```
/usr/bin/python3 -I probe_angle_domain.py          # 直接跑, 云台在 /dev/ttyUSB0
/usr/bin/python3 -I probe_manual_log.py /tmp/log.tsv
```
注意：若上一工具退出时发过 STOP（如 gimbal_selftest/驱动），需先发 START（probe 脚本会在
首包发 cmd=2 的场合自行处理；手动场景用 probe_rate_fpv_domain.py 开头补发）。

## `mission_live.py` — MISSION 模式真机验证

真云台 + 真节点（节点直连云台串口）+ 假飞控(TCP) + 闭环 LOS 仿真（订阅 /fpv/gimbal 按固定世界目标
计算 LOS，框出图像即不发）。按**立装** C20S 设计（2026-12-14）：AIM 停在机头上方 80°，MISSION 窗口
`[-90+pitch_mission_min, -90+pitch_mission_max]`（默认 −20/45 = 机头上方 45° 到过顶 20°，经安装换算
到关节域 [−45°, 20°]）。场景：AIM 基线 → 进 MISSION → 目标在 AIM 线上方 → 目标逐级下移（每级
≤ 15°、始终在视场内，每一级都要收敛）→ LOS 停发保持 → 退 MISSION 回 AIM → 解除武装。

```
ROS_DOMAIN_ID=<id> python3 mission_live.py                       # 云台在 /dev/ttyUSB0
ROS_DOMAIN_ID=<id> python3 mission_live.py --port /dev/ttyUSB1 --targets 88 75 60 48 60
ROS_DOMAIN_ID=<id> python3 mission_live.py --binary /path/to/custom_link_bridge_node --set gimbal.pitch_mission_max:=0.0
```

窗口边界没经安装换算的桥（2026-12-14 之前的版本）在 P3 起全部失败：目标在光轴下方时相机不动
（真机台架实测 97/97 个采样的俯仰指令为 0）。注意：armed 必须先于 mission 置位（同时置位会因
mission_blocked 锁存而进不了 MISSION——真机流程中由拦截器保证此顺序）；假飞控 0x12 的 mode_flags
需带 OFFBOARD 位 (1<<13) 使 rc_manual=false；0x10 必须是完整 24 字节帧（节点丢弃短帧）。

## 立装 C20S 台架实测（2026-12-14，fw38，`doc/gimbal_protocol_verified.md` 的补充）

- 关节零位（编码器 0）光轴朝天；抬头正的关节角朝天顶后方（机尾）增大，朝机头一侧为负。
  云台 IMU 俯仰 ↔ 关节：80° ↔ −12°…−10°，水平 ↔ −96°，过顶 110° ↔ +16°（关节零位处 IMU 读 91°）。
- **定位要用 LOCK+角度（云台 IMU 俯仰域）或 LOCK+真实角速度**：FPV+角度只有 op=0（回零）有效，
  非零 op 在天顶附近推不动相机（关节只在 ±1° 内蠕动）。
- LOCK+真实角速度 5–150°/s：起动延迟 30–80 ms，平均速率偏差 ≤15%，停指令后多余行程 ≤7°；600°/s
  也执行。云台 IMU 俯仰在 ±180° 回绕（关节 +117.6° 时读 −147.6°）；机尾侧机械行程 ≥ 117.6°。
- 编码器相对云台 IMU 自稳基准的偏差随角度变：`cam − (90 + 关节)` 在水平 +6.5°、20–70° 为
  +5…+7.4°、80° 为 +1…+2°、91–95° 约 0°；往返重复性 ≤ 0.5°。哪一侧是非线性的（编码器/传动还是
  云台 IMU）需要光学基准才能判定。
- 不要在节点和云台之间接转发行（如 Python pty 中继）：转发卡顿造成的反馈延迟（约 90 ms）会让
  AIM 速率环（增益 8/s）发散，云台以 600°/s 甩动。
