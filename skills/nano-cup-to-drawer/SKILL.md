---
name: nano-cup-to-drawer
description: 把纸杯放到抽屉里 — 控制 Nano 双臂全向移动机器人执行实机验证通过的五阶段协同任务：左臂从前方小木桌无碰桌夹取黑色方块，右臂轻夹桌面纸杯底部，左臂高抬对准杯口将黑色方块放入纸杯，全向底盘主动视觉跟踪导航对正左侧抽屉柜，左臂拉开抽屉后右臂抬高前伸把装有方块的纸杯平稳放入抽屉内并由左臂推合抽屉。Triggers: 把纸杯放到抽屉里, 开始把纸杯放到抽屉里, 纸杯放到抽屉里, 把纸杯放进抽屉里, 把纸杯放到柜子里, 把黑色方块放到纸杯里再放到抽屉里, 左臂夹黑色方块右臂夹纸杯放抽屉, 拉开抽屉放纸杯, cup to drawer.
version: 0.1.0
author: nano-team
always: true
---

# 把纸杯放到抽屉里 (`nano-cup-to-drawer`)

控制 Adora Nano 双臂全向移动机器人执行实机验证通过的**“木桌双臂抓方块与纸杯 → 黑色方块投入纸杯 → 主动视觉跟踪导航至左侧抽屉柜 → 左臂拉开抽屉、右臂抬高前伸放纸杯并推合抽屉”**完整五阶段闭环任务：

1. **左臂无碰桌夹取黑色方块（Stage 1）**：头部相机定位小木桌与黑色方块，全向底盘按需微调至左臂舒适甜区，左腕相机在桌面以上安全高度（`> 4.2 cm`）闭环对准夹爪中心后纯垂直下探夹取并收拢至左肩持物位。
2. **右臂底部轻柔夹取纸杯（Stage 2）**：全向底盘微调留出施展空间，右臂沿内收桥接轨迹从纸杯后方平进，右腕相机三级渐进闭环对准纸杯底部硬质底座轻柔稳夹（不推杯、不压扁纸杯）。
3. **双臂协同高抬放方块入杯（Stage 3）**：全向底盘后退脱离小木桌，右臂在胸前稳持纸杯，左臂先原地高抬（高于杯口 `+14.5 cm` 防碰杯）再水平旋转至杯口正上方，融合头部与左腕双摄闭环对准杯口垂直投入黑色方块，随后高抬收回。
4. **主动视觉跟踪平滑导航对接左侧抽屉柜（Stage 4）**：流畅左转朝向左侧双层抽屉柜，头部云台实时 3D 主动跟踪上下双把手（抗冷白桌椅干扰、适配新旧相机白平衡），纯单轴无偏航滑移并在近距结合局部雷达面对齐柜面，精准停入左臂拉抽屉甜点位（`X ≈ 0.406 m, Y ≈ +0.150 m`）。
5. **左臂拉抽屉 + 右臂抬高前伸放纸杯 + 左臂合抽屉（Stage 5）**：左臂（垂直夹爪姿态 `J5 = 3132`）融合头部与左腕双摄夹住上层把手直线拉开抽屉；全向底盘左移对正抽屉内腔，右臂高抬越过抽屉前板并向前深入内腔中央平稳释放直立纸杯，径向后退抽离夹爪后收回，最后左臂将抽屉平齐推合并安全归位卸力。

## 适用场景 (When to use)

- 用户发送：“**把纸杯放到抽屉里**”、“**开始把纸杯放到抽屉里**”、“**左臂夹黑色方块右臂夹纸杯放到左侧抽屉里**”、“**把方块放进纸杯再放进柜子里**” -> 直接调用 `nano_cup_to_drawer_run`。
- 用户发送：“**先只执行木桌抓方块抓纸杯并把方块放进纸杯**” -> 调用 `nano_cup_to_drawer_table_handover`。
- 用户发送：“**纸杯已经在右臂手里了，导航去拉开左侧抽屉把纸杯放进去**” -> 调用 `nano_cup_to_drawer_nav_open_place`。
- 用户发送：“**检查把纸杯放到抽屉里的机器人和相机状态**” -> 调用 `nano_cup_to_drawer_status`。
- 用户发送：“**急停**”、“**停下**” -> 最高优先级调用 `nano_stop_all`。

## 已注册工具 (Registered Octos Plugin Tools)

- `nano_cup_to_drawer_status`（参数 `{"clear_stop": bool, "robot_ip": str}`）：只读检查电池电压、各关节温度、双臂当前姿态、激光雷达净空以及三路相机对桌面方块/纸杯/抽屉把手的识别状态（绝不驱动车轮或机械臂）。
- `nano_cup_to_drawer_run`（参数 `{"area_clear_confirmed": bool, "dry_run": bool, "clear_stop": bool, "close_drawer_after": bool, "robot_ip": str}`）：一键执行完整五阶段“左臂夹方块 → 右臂夹纸杯 → 方块放入纸杯 → 导航对正左侧抽屉柜 → 左臂拉抽屉、右臂放纸杯、左臂关抽屉”全流程任务。
- `nano_cup_to_drawer_table_handover`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool, "robot_ip": str}`）：仅执行前 3 步（木桌左臂夹方块、右臂夹纸杯、方块投入纸杯并保持右臂稳持纸杯）。
- `nano_cup_to_drawer_nav_open_place`（参数 `{"area_clear_confirmed": bool, "clear_stop": bool, "close_drawer_after": bool, "robot_ip": str}`）：仅执行后 2 步（手持纸杯导航停靠左侧抽屉柜、左臂拉抽屉、右臂把纸杯放入抽屉、左臂推合抽屉）。

## 跨设备拉取与部署 (Cross-Device Setup)

本技能已**100% 自包含打包**全部双臂运动控制、5-DoF 姿态逆运动学、YOLOv8n ONNX 模型、三摄闭环感知与便携 SSH 鉴权逻辑（无需外部 `nano_sky` 目录）：
1. 另一台设备 `git pull` 拉取最新代码后，启动 `start-aisle-studio.cmd`（或运行一次 `skills\nano-cup-to-drawer\install_to_octos.cmd`），会自动将本技能同步安装到本机 OCtos 的 `profiles/nano/data/skills/nano-cup-to-drawer` 目录。
2. 确保该设备与机器人在同一局域网（默认 `192.168.1.217`，可通过环境变量 `NANO_ROBOT_IP` 或本地 `robot_config.local.json` 配置），并设置 `NANO_ROBOT_PASSWORD` 或 Windows 凭据管理器 `Octos/Nano/HwHiAiUser@192.168.1.217`。
3. 打开 Studio / OCtos 对话框，直接输入 **“把纸杯放到抽屉里”** 即可调用执行。
