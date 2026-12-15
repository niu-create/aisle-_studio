---
name: nano-mobile-grasp
description: Autonomous 3-camera + dual-wrist RGB-D room target search, Kiwi omni-base closed-loop visual docking, seamless right-arm 3D grasp handoff, and global emergency stop for the untethered Adora Nano robot.
version: 0.3.0
author: nano-team
always: true
---

# nano-mobile-grasp (Nano 三摄融合移动寻物精停靠与机械臂夹取 + 全局急停)

控制纯电池 Wi-Fi 运行的 Adora Nano 机器人，协同**头部广角相机（`cam6` + 双轴云台 `ID 10/11`）**、**右腕 Orbbec Gemini 335 RGB-D（`:8891`）**与**左腕 Orbbec Gemini 335 RGB-D（`rgbd/16`）**，在房间内自动定位目标物品、闭环驱动三轮全向底盘精确停靠至右臂抓取甜区（底盘系 `[0.352, -0.212] m ± 2.5 cm`），确认底盘零速卸力后无缝交接 `nano-right-ground-grasp` 完成 3D 闭环夹取，并生成供远端 Studio 监督学习使用的 `episode_feedback.json`。

## When to use (适用场景与技能分工)

1. **全局紧急停止（最高优先级）**：
   - 当用户发送“急停”、“停下”、“立即停止”时，立即调用 `nano_stop_all`。
2. **需要移动底盘寻物、自动导航靠近并夹取（或目标距离超过静态臂展 `> 0.44 m`）**：
   - “自动导航过去夹取方块” / “移动过去抓黑色方块” / “房间寻物并夹取” / “先导航精停靠到方块旁边” -> 使用本技能 `nano-mobile-grasp`。
3. **机器人已停在物品旁、无需挪动底盘的原地静态抓取**：
   - “帮我夹取黑色方块”（不要求移动底盘且目标已在右臂视野内） -> 继续使用已冻结稳定的 `nano-right-ground-grasp`。

## Safety rules (安全规则)

1. 本技能会驱动真实全向底盘在地面移动并操作右臂。启动真实运动（`area_clear_confirmed: true`）前：
   - 必须先调用 `nano_mobile_grasp_status` 检查电池电压（`>= 10.5 V`）、轮电机/云台/右臂温度（`< 50 °C`）、急停锁状态以及三路相机目标定位与前方净空；
   - **必须先请现场人员确认机器人周围 1 米范围内无人且地面无障碍物**（确认回复须包含“无人”或“无障碍”，如“确认无人，可以移动夹取”）。
2. 如在执行前曾触发过 `nano_stop_all`（`dora_stop_latched: true`），重新启动前需在 `status` 或 `run` 中显式传 `clear_stop: true` 解锁。

## Registered Octos Plugin Tools (已注册工具)

- `nano_stop_all`（参数 `{}`）：立即写 `/tmp/dora_stop`、取消 Dora 导航并将底盘三轮清零卸力。
- `nano_mobile_grasp_status`（参数 `{"clear_stop": bool}`）：预检电池、全向轮、云台、双臂位姿及三摄 3D 目标融合定位；当头部相机当前视角未见到目标时，自动控制头部双轴云台（左右 `ID 10` + 上下 `ID 11`）微步蛇形扫描直到锁定并对准物品（轮与双臂保持零扭矩静止）。
- `nano_mobile_grasp_dock`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "clear_stop": bool, "max_dock_iters": int}`）：仅执行三摄寻物与全向底盘微步闭环精停靠（停入 `[0.352, -0.212] m` 甜区后停车卸力，不闭爪）。
- `nano_mobile_grasp_run`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "clear_stop": bool, "max_dock_iters": int}`）：执行完整“三摄寻物 -> 全向底盘闭环精停靠 -> 零速卸力交接右臂 3D 夹取 -> 输出 `episode_feedback.json`”。
