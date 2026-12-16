---
name: nano-left-black-block
description: 根据标定后的黑块与落点中心坐标，预测 Adora Nano 左臂桌面抓放的仿真参考关键帧，并回传现场结果。
---

# Nano 左臂黑块抓放

适用于本项目已标定限位的左臂、边长 28 mm 的黑色正方体、固定桌面和已知底座坐标系。训练数据里黑块绕 Z 的角度固定为约 80.21°，桌面在 base_link 中约为 0.2150 m。方块和目标的 Z 均指方块中心。发布包内的 evaluation.json 给出该版本的实际仿真成绩和拒绝数。这是位置条件的回归模型；相机识别、手眼标定、实时关节伺服和现场验收由接收平台提供。

## Agent 调用

安装 Python 3 和 NumPy，在解压目录执行 `python nano_position_skill.py predict --request example-request.json`，也可把请求 JSON 写到标准输入。请求示例中的坐标用于联调；实际测试应替换成相机测量值。输入 frame=base_link、arm=left、block_edge_m=0.028、pick_m 和 goal_m，单位米。两个中心都应位于同一个已标定桌面上。模型包含训练集在这些区域内实际覆盖的点。输入超出范围时返回 status=rejected 和非零退出码。

成功返回 model_version、joint_names 和 stages。每段包含 phase、六个关节参考角 q_rad（弧度）、duration_s（秒）。folded 是本次演示的起点。接收端应比对实际姿态、机械臂型号和标定；从真实当前姿态独立做可达性、碰撞、关节限位和时间参数化检查。仿真关键帧需要经过接收端控制器。先在物体上方验证空载对位，再验收抓取。若工作区、姿态或测量不匹配，返回原因。

深度相机更新了位置时，可在抓取前再次调用 predict，结合当前关节状态规划接下来尚未执行的阶段。保留现场阶段进度，避免重复执行起步、合爪或释放。夹住后用实际接触反馈及物体随动确认，再转入搬运。合成图像、RGB-D 或点云均不直接输入此版本模型。

## 回传现场数据

用以下命令生成一份记录模板。每次试验使用唯一 trial_id，记录实际使用的模型版本、相机与机械臂标定版本以及**现场测量的**抓取和落点坐标。

    python nano_position_skill.py feedback-template --request example-request.json --trial-id station01-001 --out station01-001.json

现场保留同步的图像、时间戳、关节指令和实际反馈。模板 stages 中每项 q_rad 要填写人工验证成功的实际执行目标（六关节，顺序见 joint_names）；留空表示还没有标签。原样复制模型预测不能提供纠正信息。outcome 可填 success、failed 或 aborted，operator_verified 默认为 false。附上 evidence 指向原始记录。预先留出的现场测试批次填写 split=test。失败、未核验和测试记录留作分析，不用于拟合。成功并核验过的 train 记录用于更新。一个反馈目录应累计保留所有历史训练记录，模型每次从相同的仿真数据与累计反馈重新拟合。

## 在 Studio 工程中复训与验收

工作目录为 tools/aisle_workbench，使用 Studio 的 Python 仿真环境。下列路径可替换为 D 盘绝对路径，各轮使用新的输出目录和文件。

    python nano_position_batch.py --seed 31107 --count 100 --out train
    python nano_position_skill.py fit --train train --urdf ../../data/adora_nano/adora_nano.urdf --feedback real-feedback --out model-v2.json
    python nano_position_batch.py --model model-v2.json --seed 41258 --count 30 --out evaluation-v2

首次训练省略 --feedback。新版本可以复跑固定测试集作对照；针对测试结果调参后，再留一批新位置作最终验收。simulated trials 的 observations.json 保存关节、指令、物块和接触轨迹。程序使用 Nexus3D CPU 独立评分，模型根据输入坐标预测关键帧；实机测试由接收端反馈。此版本只覆盖示例桌面局部区域，改变物块朝向、桌高或机器型号后应单独采集和验证。
