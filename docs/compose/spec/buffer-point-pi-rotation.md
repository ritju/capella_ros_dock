---
feature: buffer-point-pi-rotation
status: delivered
updated: 2026-08-11
branch: fix/buffer-point-pi-rotation
commits: b6d8c67..888b8c9
---

# Fix ANGLE_TO_BUFFER_POINT π-Rotation

## Report

**What was built** — 修复角度偏差 π（前后颠倒）时 `ANGLE_TO_BUFFER_POINT` 转不动的三处问题。M1：`LOOKUP_MARKER` 不再用 theta_positive/theta_negative 择优反向吸收 π，改为强制转到 `yaw_fwd = buffer方向 - π` 并 `drive_back=false`，同时删除 `ANGLE_TO_GOAL` 的 `|current_angle|≈π` 假收敛旁路。M2：buffer 点按真实 yaw 换算到 base_link，与 `base_link_x/y` 同一 `dis·(cos,sin)` 约定。M3：旋转碰撞改 0.3s 短窗预测，去掉当前 footprint LETHAL 一票否决，近窗 LETHAL 仍停转并 WARN。

**Verification** — `colcon build --packages-select capella_ros_dock` PASS。代码走查：dummy yaw=π & target=π → `yaw_fwd=0`、`dist=±π`（会转）；dummy yaw=0 & target=π → `dist=0`（正常路径不回归）。garage_test `drive_back=true` 保留；MOVE_TO_BUFFER_POINT/GO_TO_GOAL 平移碰撞窗口未动。自动评审子代理超时取消，改为按 acceptance 人工核对 diff 与源码。

**Journey log**
- drive_back 公式在 `target≈yaw+π` 时会选 `dist=0`+反向，看似「省了 π 旋转」，但 yaw 停在 π，后续 `drive_backwards=true` 的 GO_TO_GOAL 方向反了——M1 必须强制转到 canonical 朝向
- M2 的 buffer 点固定减 `base_link_dummy_dis` 与 `base_link_x/y` 的 yaw 相关换算不一致，yaw=π 时横向差 2·dis≈0.6m，会把目标角扭歪
- M3 的 5s 旋转扫掠在近桩膨胀区几乎必 LETHAL，是「无法旋转」的另一半根因；短窗只看近身 0.3s

## [S1] Problem

角度偏差为 π（前后颠倒）时，`ANGLE_TO_BUFFER_POINT` 无法旋转到位。三处叠加：

1. **M1** drive_back 公式在 `target≈yaw+π` 时算出 `dist=0` 并改反向行驶，yaw 停在 π，后续 `GO_TO_GOAL_POSITION`（`drive_backwards=true`）方向反了
2. **M2** buffer 点换算固定减 `base_link_dummy_dis`，不看 yaw；yaw=π 时与 `base_link_*` 差 2·dis≈0.6m，目标角被扭歪
3. **M3** 旋转前 `footprintCostAtPose` 当前位姿 LETHAL 或 `collision_cost` 5s 扫掠 LETHAL 就 `angular.z=0` 一票否决，近桩膨胀区下大角度转不动

## [S2] Design

### S2.1 M1 — 强制转到正向行驶朝向

`LOOKUP_MARKER` 计算 drive_back 处（`simple_goal_controller.cpp`）：

- `yaw_fwd = normalize(robot_angle_to_buffer_point_yaw - π)`（dummy 对准「前进即朝 buffer」）
- `dist_buffer_point_yaw = shortest_angular_distance(robot_yaw_charger_, yaw_fwd)`
- 取消 `theta_positive/theta_negative` 择优反向；`drive_back` 恒 `false`
- `garage_test` 的 `drive_back=true` 长距离中间点路径保持不变
- 删除 `ANGLE_TO_GOAL` 的 `|current_angle|≈π` 假收敛旁路

### S2.2 M2 — buffer 点按真实 yaw 换算

```cpp
buffer_goal_point_x_base_link = buffer_goal_point_x - base_link_dummy_dis * cos(robot_yaw_charger_);
buffer_goal_point_y_base_link = buffer_goal_point_y - base_link_dummy_dis * sin(robot_yaw_charger_);
```

与 `base_link_x/y` 同一约定。

### S2.3 M3 — 旋转碰撞短窗预测

旋转路径（ANGLE_TO_BUFFER_POINT / LOOKUP_MARKER / ANGLE_TO_X_POSITIVE_ORIENTATION）：

- 去掉「当前 footprint LETHAL 则 angular.z=0」的一票否决
- `predict_time = min(0.3, |dist|/ω)`，不再用 `collision_predict_time(5s)`
- 近窗仍 LETHAL 则停转 + WARN

## [S3] Out of Scope

- 不改 GO_TO_GOAL_POSITION / GOAL_ANGLE / UNDOCK 平移碰撞策略
- 不改 `collision_predict_time` 默认值
- 不覆盖 `garage_test` 的 drive_back=true 路径

## Tasks

- [x] T1: M1 强制 yaw_fwd 旋转 + 删 980 旁路 — acceptance: dummy yaw=π 时请求非零角速度转到 yaw_fwd，ANGLE_TO_GOAL 不再以 |current_angle|≈π 判收敛 (covers: S2.1)
- [x] T2: M2 buffer 点 yaw 换算 — acceptance: 与 base_link_x/y 同一 dis·(cos,sin) 约定 (covers: S2.2; depends: T1)
- [x] T3: M3 旋转碰撞短窗 — acceptance: 旋转 predict_time≤0.3s，当前 footprint LETHAL 不再单独否决；近窗 LETHAL 仍停 (covers: S2.3; depends: T1)
