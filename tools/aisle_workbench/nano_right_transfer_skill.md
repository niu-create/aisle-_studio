---
name: nano-arm-transfer
description: Interpret the verified Nano single-arm cube simulation and bind a pick-and-place request to the receiving platform.
version: 1.0.0
always: false
---

# Nano 单臂方块抓取

先读取 task.json 的关节顺序、单位、坐标系和成功条件，再核对 result.json 的 task_success 和各项 checks。observations.json 是 50 Hz 的仿真指令、关节反馈、方块位置和接触记录。simulation.mp4 是旁观视角。

## 在接收端执行

若 task.json 的 schema 为 `nano.scene-box-lift-hold.v1`，请在 simulation_fixture.start_pose 查看初始姿态。右臂采用实测夹爪朝下姿态，左臂采用夹爪朝上的折叠姿态。阶段名 folded 表示起步，随后机械臂接近、下降、合爪、提起并保持。验收要求物块底面相对初始支撑面抬高超过 25 毫米，末段连续一整秒双指接触且没有其他支撑。现场初始姿态和物块坐标须独立标定。

由接收平台提供机器人适配器。按 task.json 的 arm 读取现场对应手臂的关节名称、零位、限位和夹爪反馈；把实际方块中心、桌面高度、目标区和夹爪 TCP 统一变换到 base_link。缺少任一标定或物体超出可达范围时，返回 needs_calibration 或 unreachable。

按现场物体和目标位姿重新求解接近、下降、合爪、提起、搬运、下降、松开和撤离。task.json 中的角度和时长是复现实验的参考。执行端使用其已标定的速度、力矩、碰撞、停机和授权机制。用实际夹持反馈或相机确认方块随夹爪抬起，放下后确认目标区内稳定。返回实际轨迹、成功或失败阶段和现场证据。

## 复跑仿真

在解压目录安装 requirements.txt，然后运行：

    python reproduce.py --model-dir model --out replay

若包内含 scene-task.json，本次使用任务中绑定的场景。task.json 的 binding 标明场景版本、物体与放置面 ID、桌面偏移和底座坐标。复跑脚本自动读取同目录的场景快照。仿真采用场景提供的碰撞盒，使用重力 9.81 m/s²。

本包使用基座固定的 Nano 单臂、底座碰撞网格、固定桌面和自由方块。未模拟另一条手臂、移动底盘、现场障碍与腕部视觉识别。首段 folded 记录仿真停放位，approach 记录从停放位展开到预抓位的过程。现场执行须另外规划从当前姿态到预抓位的路径。没有实机驱动或训练权重。
