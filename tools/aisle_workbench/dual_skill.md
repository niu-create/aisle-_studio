---
name: nano-dual-transfer
description: "Nano 双臂仿真，左臂抓白块并收回等待，右臂抓黑块，两臂同时持物后依次放下。"
---

# Nano 双臂搬运

仅用于 Studio 仿真验证，无硬件接口。使用固定朝向 −90° 的平移底盘。左臂持白块等待，右臂提起黑块后，先左后右放置。放置方式见 mission.json 的 placement。stack 要求放置台支撑白块、白块支撑黑块。side_by_side 按房间内两个相邻落点放置。

解压后在技能目录执行 `python runtime/skill.py example-request.json`。Octos 工具名为 `nano_dual_transfer`，输入按 example-request.json，解析 output 中的 JSON。房间中心为原点，+X 向内，+Y 向左，单位米。white_xy_m 为地面 6 厘米白块中心，black_xy_m 为箱顶 3 × 2 × 3 厘米黑块中心，箱体与黑块一起移动。

原点位返回已验证的 simulation_reference。换点位需安装 requirements.txt 中的依赖，重新运行 Nexus3D CPU（随包程序仅适用于相同操作系统和架构），只有 simulation_passed 可作为新仿真参考。超范围、意外碰撞、持物或落稳检查失败时不返回动作方案。更换房间、物体尺寸、放置台或手臂分工需要重新验证。plan.stages 中 command_rad 和 q_rad 按 joint_order 先左后右，各六个关节。不得将阶段终点直接下发真机。
