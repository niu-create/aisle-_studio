---
name: nano-clean-trash
description: 清扫垃圾 — 控制 Nano 机器人从起点协同头部与双腕 RGB-D 摄像头检索地面垃圾（黑色方块、白色纸团），自动走过去依次夹起并扔进房间右侧敞口小盒垃圾桶。Triggers: 清扫垃圾, 打扫垃圾, 捡垃圾, 清理地面垃圾, 夹纸团, 白色纸团, 扔进垃圾桶, 扔到小盒子里, clean trash.
version: 0.1.0
author: nano-team
always: true
---

# 清扫垃圾 (`nano-clean-trash`)

控制纯电池 Wi-Fi 运行的 Adora Nano 机器人从房间门口起点出发，协同**头部双轴云台广角相机（`cam6`）**与**左右双腕 Orbbec Gemini 335 3D 深度相机**检索地面环境中的垃圾（**地面黑色方块** + **白色纸团**），自动全向导航过去依次夹起，并定位房间右侧作为垃圾桶的**敞口小纸盒**，走过去悬停在内腔正上方张爪投放，循环清扫直到地面干净。

## 适用场景 (When to use)

- 用户发送：“**清扫垃圾**”、“**开始清扫地面垃圾**”、“**把地上的纸团和黑色方块捡起来扔进小盒子里**”、“**捡起白色纸团扔到垃圾桶**” -> 调用 `nano_clean_trash_run`。
- 用户发送：“**看下地上的垃圾和垃圾桶识别到了吗**”、“**检查清扫垃圾状态**” -> 调用 `nano_clean_trash_status`。
- 用户发送：“**急停**”、“**停下**” -> 最高优先级调用 `nano_stop_all`。

## 已注册工具 (Registered Octos Plugin Tools)

- `nano_clean_trash_status`（参数 `{"clear_stop": bool, "no_head_scan": bool}`）：只读检查硬件与三路相机对**白色纸团**、**地面黑色方块**及**敞口小盒垃圾桶（内腔中心 + 盒沿高度）**的 3D 识别结果。
- `nano_clean_trash_run`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "clear_stop": bool, "max_items": int, "max_dock_iters": int}`）：直接执行完整“检索地面垃圾 → 靠近 3D 闭环夹取（区分软质纸团防压扁与硬质方块）→ 持物寻找右侧小盒垃圾桶 → 盒顶内腔正上方张爪投放 → 循环清扫下一件垃圾”全流程任务。
