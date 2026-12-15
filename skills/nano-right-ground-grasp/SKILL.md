---
name: nano-right-ground-grasp
description: Use the Nano robot's RIGHT arm (A arm) + right-wrist Orbbec Gemini 335 RGB-D camera (port 8891) + head camera (cam6) to locate, grasp, lift (+9.5 cm), verify, gently place back, and fold for the black block on the floor or cardboard box. Physical robot action.
version: 0.2.0
author: nano-team
always: true
---

# nano-right-ground-grasp (Nano 右臂双摄 3D 闭环夹取黑色方块)

控制 Nano 机器人的**右臂（A 臂，串口 `5B8E112751`）**结合右腕 Orbbec Gemini 335 RGB-D 深度相机（`http://192.168.1.109:8891`）与头部相机（`cam6`）完成地面/纸盒上方黑色方块的 3D 闭环定位、夹取、抬升校验、平稳放回与折叠卸力。

**硬件边界：** 全程不移动底盘（`不挪动地盘`），绝不触碰左臂（`B` 臂负责关闭阀门技能 `nano-valve-close`）。

## When to use (适用场景)

当用户要求使用**右臂**检查、定位、抓取/夹取**黑色方块（地面或纸盒上的方块）**，或将右臂收回初始姿态时使用本技能：
- “启动右臂夹取黑色方块” / “右臂抓方块” / “测试右臂抓取技能”
- “检查右臂状态和摄像头”
- “右臂回到初始姿态” / “结束右臂抓取任务”

## Safety rules (安全规则)

1. 本技能会驱动真实机械臂。正式启动运动（`area_clear_confirmed: true`）前：
   - 先调用 `nano_right_grasp_status` 检查右臂各关节温度（`< 45 °C`）及相机/方块可见性；
   - **必须先请现场用户确认机器人右臂周围 50 cm 内无人**（若用户当前消息已明确确认安全或明确下令“周围无人直接启动”，方可传 `area_clear_confirmed: true`；否则先汇报 `status` 检测结果并请用户确认周围安全）。
2. 严禁盲目谎报成功：必须依据返回 JSON 中的 `result`（`grasped_and_lifted` vs `closed_empty_jaws`）、`grasp.grip.holding_object`、`grasp.grip.wrist_in_jaw.dark_pixels`、`grasp.grip.air_load` 以及 `snapshots`（`before` / `lifted` / `after`）如实汇报。

## Octos chat (Octos 对话工具调用规范)

**严禁在 Octos 中使用 `exec_command` / shell 命令调用本技能**（沙箱默认禁网且无法访问 Windows 凭据管理器）。必须通过 `discover_tools`（按精确工具名）+ `run_tool` 调用以下已注册插件工具：

1. `nano_right_grasp_status`（参数 `{}`）：
   - 只读预检，不移动机械臂。返回右臂 `A` 关节温度/位置/扭矩、三路相机截图路径，以及右腕 RGB-D（`block`）和头部相机（`head_block`）的黑色方块识别结果。
2. `nano_right_grasp_run`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "allow_j2_recover": bool, "target_uv": string}`）：
   - `{"dry_run": true}`：仅执行 3D 识别与极坐标逆解规划，不移动右臂。
   - `{"area_clear_confirmed": true}`：在预检通过且用户确认安全后，执行完整闭环流程：
     1) `OBS_A` 双摄锁定方块 3D 坐标与 `J1` 回转中心极坐标手眼映射；
     2) 高空（`~19 cm`）`J1` 回转到位 + 右腕立体深度二次闭环对准（`< 1.5 mm`）；
     3) 4 段编码器零速到位垂直下探（带接触负载保护，不推走纸盒）；
     4) 零速完全闭爪夹紧 -> 抬升 `+9.5 cm` -> 三重传感器校验（舵机空中夹持位置/负载 + 腕部爪间黑块像素 + 头部相机离盒校验）；
     5) 确认下放到位（盒面 `+6 mm` 零速到达）后张开夹爪平稳放回方块 -> 垂直退回 -> 平滑折叠至 `REST_A` 并释放扭矩。
3. `nano_right_grasp_fold`（参数 `{}`）：
   - 松开右臂夹爪（`1755`），平滑收回初始折叠姿态 `REST_A` 并安全释放扭矩。

## Reading the result (结果判读)

| `result` | 含义 | 处理方式 |
|---|---|---|
| `grasped_and_lifted` | 三重传感器确认夹住黑色方块并抬升 `+9.5 cm`，随后已平稳放回纸盒并折叠卸力 | 如实告知成功，展示耗时、夹持负载/像素及 `snapshots` 路径 |
| `closed_empty_jaws` | 夹爪闭合到底但未夹住物体（已自动归位卸力） | 如实告知未夹住，提示检查方块位置，不要谎报成功 |
| `block_not_visible` | 腕部深度相机与头部相机均未检测到黑色方块（已自动归位卸力） | 请用户确认黑色方块已放置在右臂前方纸盒或地面视野内 |
| `preflight_failed` | 关节温度 `>= 45 °C` 或寄存器预检未通过 | 汇报 `preflight.fails` 与各关节温度，等待降温 |
