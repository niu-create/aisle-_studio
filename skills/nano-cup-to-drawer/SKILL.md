---
name: nano-cup-to-drawer
description: 把纸杯放到抽屉里 — 控制 Nano 双臂全向移动机器人执行实机验证通过的五阶段协同任务：右臂水平稳夹前方小木桌上的纸杯并移至胸前协同位，左臂无碰桌夹取黑色物块并高抬投入纸杯内，全向底盘退离木桌后主动视觉+雷达导航平行停靠左侧抽屉柜，三摄立体标定左臂拉开抽屉，右臂把装有黑色物块的纸杯平稳放入抽屉内，最后左臂平齐推合关上抽屉并双臂安全归位。Triggers: 把纸杯放到抽屉里, 开始把纸杯放到抽屉里, 纸杯放到抽屉里, 把纸杯放进抽屉里, 把纸杯放到柜子里, 把黑色方块放到纸杯里再放到抽屉里, 夹纸杯和黑色物块放到杯子里面然后放到抽屉并关上, 左臂夹黑色方块右臂夹纸杯放抽屉, 拉开抽屉放纸杯, cup to drawer.
version: 0.2.0
author: nano-team
always: true
---

# 把纸杯放到抽屉里 (`nano-cup-to-drawer`)

控制 Adora Nano 双臂全向移动机器人执行实机验证通过的**“右臂夹纸杯 → 左臂夹黑色物块投入纸杯 → 导航平行停靠左侧抽屉柜 → 左臂拉开抽屉、右臂将装有物块的纸杯放入抽屉、左臂推合关平抽屉”**完整闭环任务：

1. **右臂水平稳夹桌面纸杯（Stage 1）**：头部相机定位小木桌与直立纸杯，全向底盘微调至右臂甜区，右腕相机闭环对准纸杯左壁与下腰部轻柔稳夹（防后推、防压扁），平稳抬离桌面并移至胸前双臂交接位。
2. **左臂无碰桌夹取黑色物块并高抬投入杯内（Stage 2）**：头部与左腕相机双级悬停闭环对准桌面黑色物块（保持安全桌面净空），垂直下探稳夹后原地高抬越过右腕相机罩上方（`TRUE_Z = 0.526 m`），精准对准杯口将黑色物块投入纸杯内，随后左臂折叠归位、右臂收至胸前直立稳持位。
3. **退离木桌与主动视觉+雷达导航停靠左侧抽屉柜（Stage 3 & 4）**：全向底盘平滑退离小木桌，左转 `90°` 朝向左侧双层抽屉柜，头部云台实时 3D 跟踪上下双把手并结合 2D 激光雷达将车身与柜面平行摆正，精准停入拉抽屉甜点位。
4. **三摄立体标定左臂拉开抽屉 + 右臂放纸杯 + 左臂平齐关上抽屉（Stage 5）**：融合头部、左腕、右腕三摄立体标定上层把手深度，左臂（`J5 = 3132`）水平夹稳把手配合底盘直线拉开抽屉（行程约 `14.7 cm`）并视觉确认开启；全向底盘横移对正抽屉内腔，右臂高抬越过抽屉前板将装有黑色物块的纸杯平稳放入内腔中央后安全撤出；最后左臂推合抽屉并通过上下双把手共面视觉校验（`upper_vs_lower_plane_invariant`）确认完全关平，双臂阻尼归位卸力。

## 适用场景 (When to use)

- 用户发送：“**把纸杯放到抽屉里**”、“**夹纸杯和黑色物块放到杯子里面然后放到抽屉并关上**”、“**把方块放进纸杯再放进柜子里**” -> 直接调用 `nano_cup_to_drawer_run`。
- 用户发送：“**先只执行桌面夹纸杯并把黑色物块放进纸杯**” -> 调用 `nano_cup_to_drawer_table_handover`。
- 用户发送：“**纸杯已经在右臂手里了，导航去拉开左侧抽屉把纸杯放进去并关上**” -> 调用 `nano_cup_to_drawer_nav_open_place`。
- 用户发送：“**检查把纸杯放到抽屉里的机器人和相机状态**” -> 调用 `nano_cup_to_drawer_status`。
- 用户发送：“**急停**”、“**停下**” -> 最高优先级调用 `nano_stop_all`。

## 已注册工具 (Registered Octos Plugin Tools)

- `nano_cup_to_drawer_status`（参数 `{"clear_stop": bool, "robot_ip": str}`）：只读检查电池电压、各关节温度、双臂当前姿态、激光雷达净空以及三路相机对桌面纸杯/黑色物块/抽屉把手的识别状态（绝不驱动车轮或机械臂）。
- `nano_cup_to_drawer_run`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "clear_stop": bool, "close_drawer_after": bool, "robot_ip": str}`）：一键执行完整“右臂夹纸杯 → 左臂夹黑色物块投入杯中 → 导航对正左侧抽屉柜 → 左臂拉抽屉、右臂放纸杯、左臂推合关平抽屉”全流程任务。
- `nano_cup_to_drawer_table_handover`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool, "robot_ip": str}`）：仅执行桌面阶段（右臂夹纸杯、左臂夹黑色物块投入纸杯并退离木桌，保持右臂直立稳持纸杯）。
- `nano_cup_to_drawer_nav_open_place`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool, "close_drawer_after": bool, "robot_ip": str}`）：仅执行抽屉阶段（手持纸杯导航停靠左侧抽屉柜、左臂拉抽屉、右臂把纸杯放入抽屉、左臂推合关平抽屉）。

## 跨设备拉取与板载/桌面双模式部署 (Cross-Device & Onboard Setup)

本技能已**100% 自包含打包**全部双臂运动控制、5-DoF 姿态逆运动学、无阴影黑色物块抓取模块（`black_block_skill.py`）、YOLOv8n ONNX 模型、三摄闭环感知、便携 SSH/本地双模鉴权（`robot_auth.py`）以及板载零延迟 OctOS 执行桥（`remote_cup_to_drawer.py` / `deploy_onboard_octos.py`）：
1. 另一台设备 `git pull` 拉取最新代码后，启动 `start-aisle-studio.cmd`（或运行一次 `skills\nano-cup-to-drawer\install_to_octos.cmd`），即可自动同步安装到本机 OCtos；也可运行 `python skills/nano-cup-to-drawer/scripts/deploy_onboard_octos.py` 一键部署到机器人板载端零 Wi-Fi 图传开销运行。
2. 确保与机器人在同一局域网（默认 `192.168.1.217`，可通过环境变量 `NANO_ROBOT_IP` 或本地 `robot_config.local.json` 配置），并设置 `NANO_ROBOT_PASSWORD` 或 Windows 凭据管理器 `Octos/Nano/HwHiAiUser@192.168.1.217`。
3. 打开 Studio / OCtos 对话框，直接输入 **“把纸杯放到抽屉里”** 即可调用执行。
