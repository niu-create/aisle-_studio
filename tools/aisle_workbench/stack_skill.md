---
name: nano-stack-transfer
description: "为 Nano 右臂规划两次搬运。先将白色方块放上放置台，再取黑块叠到白块上。返回已核对的仿真方案、支撑关系和落稳检查。"
---

# Nano 双块叠放

本地仿真参考技能，无网络或硬件接口。底盘按给定路径平移，固定朝向。关节值仅用于仿真复核，不能直接下发给真机。

## 调用

解压后在技能目录执行 `python runtime/skill.py example-request.json`。Octos 调用工具 `nano_stack_transfer`，输入为示例中的 JSON，读取返回值中的 output 字符串并解析为 JSON。示例点位可直接查询。改变拾取点时需要 Python 3.12 和 `python -m pip install -r requirements.txt`，程序会重新运行 Nexus3D CPU（随包程序仅适用于相同操作系统和架构） 仿真。

- frame 为 room_center，原点为房间中心，向内为 +X，向左为 +Y。所有长度用米表示，关节角用弧度表示。
- white_xy_m 和 black_xy_m 为白块及黑块的水平中心。白块在地面，边长 0.06。黑块尺寸为 0.03 × 0.02 × 0.03，置于 0.12 × 0.10 × 0.05 的小箱上，与小箱同中心。
- 放置台固定在随包场景中，中心见 plan.stack.platform_xy_m，尺寸为 0.13 × 0.10 × 0.085。更换台子、起点或房间后需重新仿真和导出。
- 新拾取点的试算范围为白块 X 0.24 到 1.14，Y 0.12 到 0.49，黑块 X 0.25 到 1.12，Y −0.43 到 −0.16。区域内也可能求解失败。

## 验收

1. 先将白块搬到台面，底面离地 0.085，中心离地 0.115。撤爪后白块落稳，再前往小箱子。
2. 搬运黑块，将它放在白块顶面。黑块底面离地 0.145，中心离地 0.160。两次搬运全程保持双指接触。
3. 检查 plan.support_chain 为放置台、白色方块、黑块。两块中心水平偏差 plan.stack_offset_m 小于 0.010，松爪后连续稳定 plan.stack_stable_s 至少 0.5 秒，无意外碰撞。

simulation_reference 表示命中已核验样本，simulation_passed 表示新点位通过仿真。其他状态应停止，不以邻近示范代替。plan.stages 按时间排列，每段提供底盘中心、关节指令和反馈，carry 经由 via_xy_m。该技能没有实机授权，也没有验证轮胎打滑或现场障碍物。
