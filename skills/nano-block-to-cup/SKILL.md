---
name: nano-block-to-cup
description: 木桌抓方块放纸杯 — 控制 Nano 机器人右臂协同左臂侧视相机从前方小木桌夹取黑色物块，全向移动回正车身至左侧抽屉柜前，双摄闭环微调将物块精准放入纸杯内。Triggers: 抓方块放纸杯, 把黑色方块放到纸杯里, 夹取物块放到纸杯, 木桌方块放进纸杯, 放进杯子里, 抓物块投杯, block to cup.
version: 0.1.0
author: nano-team
always: true
---

# 木桌抓方块放纸杯 (`nano-block-to-cup`)

控制 Adora Nano 双臂全向移动机器人执行实机验证通过的**“前方小木桌抓取黑色物块 → 左侧抽屉柜纸杯精准投放”**全流程闭环任务：
1. **双腕协同无碰桌抓取**：右臂俯视相机（`rwrist`）锁定水平 `XY`，左臂侧视相机（`lwrist`，零力矩被动保持示教姿态）监测指尖离桌安全间隙与在桌复核（若空抓自动微调重抓）。
2. **回正车身平滑导航**：后退脱离小木桌，左转并通过 2D 激光雷达 RANSAC 拟合后墙回正车身，采用纯 `dy` + 纯 `dx` 单轴零偏航滑移至抽屉柜前方安全间距。
3. **双摄闭环对准贴近投杯**：在柜顶观测位融合头部 3D 射线与右腕杯口圆环检测闭环微调（残差 `< 6 mm`），下探贴近杯口轻张夹爪使方块落入杯底中央，最后高弧线安全收臂回 `OBS_A` 后卸力。

## 适用场景 (When to use)

- 用户发送：“**把桌上的黑色方块夹起来放到纸杯里**”、“**启动抓方块放纸杯任务**”、“**把前方小木桌的物块放进左边抽屉柜的杯子里**” -> 直接调用 `nano_block_to_cup_run`。
- 用户发送：“**只把小木桌上的黑色方块夹起来**” -> 调用 `nano_block_to_cup_pick`。
- 用户发送：“**方块已经在手里了，把它放进面前抽屉柜的纸杯里**” -> 调用 `nano_block_to_cup_place`。
- 用户发送：“**检查一下抓方块放纸杯的机器人和相机状态**” -> 调用 `nano_block_to_cup_status`。
- 用户发送：“**急停**”、“**停下**” -> 最高优先级调用 `nano_stop_all`。

## 已注册工具 (Registered Octos Plugin Tools)

- `nano_block_to_cup_status`（参数 `{"clear_stop": bool}`）：只读检查电池、温度、双臂姿态、激光雷达及三摄画面。
- `nano_block_to_cup_run`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool}`）：一键执行完整“木桌双腕抓方块 → 转身回正平移至抽屉柜 → 双摄闭环微调放进纸杯 → 安全收臂”。
- `nano_block_to_cup_pick`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool}`）：仅执行小木桌双腕协同抓取方块并保持夹持。
- `nano_block_to_cup_place`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool}`）：仅执行抽屉柜前双摄闭环微调把手中方块放入纸杯。
