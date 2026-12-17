# Adora Nano 双臂移动机器人物理参数、关节限位与控制参考（Agent / Codex 直读版）

本文档汇总了本项目已完成实机标定的所有硬件接口、关节限位、运动学安装偏置、相机内外参、激光雷达参数及已验证示教位姿，供其他 Agent（如 Codex）直接读取并操作机械臂与底盘，无需重新标定。

---

## 1. 核心控制入口（推荐直接调用）

- **控制器脚本**：`d:\nano项目\octos-service\octos-data\profiles\nano\data\skills\nano-clean-trash\scripts\agent_ctrl.py`
  （同步副本：`d:\nano项目\aisle-_studio\skills\nano-clean-trash\scripts\agent_ctrl.py`）
- **Windows Python 解释器**：`C:\Users\26485\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe`
- **常用指令**：
  - `start [--clear-stop]`：在机器人端启动常驻守护进程（`127.0.0.1:18771`），初始化底盘、双臂、LiDAR。
  - `look [--pan P --tilt T]`：采集最新头部与右腕图像（`output/agent_head.jpg`、`output/agent_rwrist.jpg`）并返回 LiDAR 位姿、云台与双臂关节/末端坐标。
  - `drive --dx X --dy Y --dyaw DEG`：全向底盘平移/原地转向（平移速度 `0.035 / 0.055 / 0.085 m/s`；**注意**：平移与原地旋转建议分两次命令执行）。
  - `arm --arm A|B [--pose obs|carry|track_fwd|track_near | --x X --y Y --z Z --pitch P] [--speed S] [--thresh T]`：内置 **3D 直线笛卡尔插补（每 `0.025 m` 步进解 IK）** 与碰撞保护（`tz < -0.10` 时启用）。
  - `grip --arm A|B --action open|close [--goal G]`：控制夹爪开合并返回实际位置与负载。
  - `stop`：平稳停靠双臂、停止 LiDAR 并全机卸力。

---

## 2. 机器人主机、串口与传感器硬件参数

| 模块 | 参数 / 设备路径 |
| :--- | :--- |
| **主机与远端 Python** | `HwHiAiUser@192.168.1.109`，`/home/HwHiAiUser/.conda/envs/gosim/bin/python` |
| **底盘 + 头部云台总线 (`PORT_BASE`)** | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79015830-if00` |
| **右臂总线 A (`PORT_A`)** | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B8E112751-if00`（舵机 ID `1..6`） |
| **左臂总线 B (`PORT_B`)** | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79018536-if00`（舵机 ID `1..6`） |
| **全向轮参数 (Kiwi Drive)** | `WHEEL_IDS = (7, 8, 9)`，安装角 `{7: 300°, 8: 180°, 9: 60°}`，`LIN_SCALE = 13350.0`，`ANG_SCALE = 1660.0` |
| **2D 激光雷达 (YDLIDAR Tmini)** | `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`，波特率 `230400`，启动 `0xA5 0x60`，停止 `0xA5 0x65`，有效角度屏蔽 `133° ~ 297°`（机体后方遮挡），有效测距 `0.25 ~ 8.0 m` |
| **本地相机 HTTP 预览服务** | `http://127.0.0.1:18765/<route>`（route 文件位于 `octos-service/astra/camera-route.local`）：`/frame/6` = 头部 RGB（`640x480`），`/frame/14` = 右腕 RGB（`640x480`） |

---

## 3. 关节限位与运动学标定参数（Feetech STS 舵机：`0..4095`，`360°/4096` 每 tick）

### 3.1 右臂 A 实测限位 (`ARM_A_LIMITS`, `analytical_ik.py`)
| 关节 | 说明 | 最小 (ticks) | 最大 (ticks) |
| :--- | :--- | :---: | :---: |
| **J1** | 底座旋转 (Yaw，中位约 `2048`) | `1159` | `2860` |
| **J2** | 大臂俯仰 (Shoulder Pitch) | `923` | `3101` |
| **J3** | 小臂俯仰 (Elbow Pitch) | `887` | `3137` |
| **J4** | 腕部俯仰 (Wrist Pitch) | `837` | `3134` |
| **J5** | 腕部旋转 (Wrist Roll，中位 `2093`) | `748` | `3346` |
| **J6** | 夹爪 (Gripper：`980` 闭合 ~ `2015` 张开) | `960` | `2164` |

### 3.2 左臂 B 实测限位与镜像偏置 (`ARM_B_LIMITS`, `tidy_sort.py`)
- **关节限位**：`J1: (1169, 3028)`, `J2: (900, 3200)`, `J3: (798, 3150)`, `J4: (873, 3166)`, `J5: (727, 3344)`
- **左臂夹爪**：`GRIP_OPEN_B = 2740`，`GRIP_CLOSE_B = 2045`
- **B 与 A 关节零点偏置 (`OFFSET_B_MINUS_A`)**：`[-118, +186, -48, +65, -29]`（即 `pos_b = pos_a + OFFSET_B_MINUS_A`）

### 3.3 运动学约束与底盘安装坐标系 (`base_link`: `+X` 前, `+Y` 左, `+Z` 上, 地面 `Z=0`)
- **URDF 关节物理弧度范围 (`rkin_geom.json`)**：
  - `q_min = [-1.91986, -1.74533, -1.69, -1.65806, -2.74385]` rad
  - `q_max = [ 1.91986,  1.74533,  1.69,  1.65806,  2.84121]` rad
- **双臂底座在底盘中的位置**：
  - `TURRET_A_CHASSIS_XY = (0.1111, -0.2300)` m，`A_IN_CHASSIS = [0.0723, -0.2300, 0.2038]` m
  - `TURRET_B_CHASSIS_XY = (0.1111, +0.2300)` m，`B_IN_CHASSIS = [0.0723, +0.2300, 0.2038]` m
  - 标定地面高度 `floor_h`：Arm A = `0.2630 m`，Arm B = `0.2867 m`
- **IK 求解注意**：调用 `rkin.Arm("A")` 时**不要**传入自定义 `limits`（其 `delta` 参数是严格绑定 `rkin_geom.json` 默认中点的）。

---

## 4. 头部云台限位与推荐视角（ID 10 Pan / ID 11 Tilt）

- **舵机 EEPROM 硬件限位**：
  - `pan (ID 10)`：`1750 ~ 2370`
  - `tilt (ID 11)`：`1700 ~ 2450`
- **程序安全限位 (`agent_ctrl.py`)**：`pan: 1760 ~ 2360`，`tilt: 1720 ~ 2440`（注意：旧版脚本曾误锁在 `2070..2395`，已解锁）。
- **头部相机安装与内参 (`multi_cam_locator.py`)**：
  - `HEAD_CAM_POS_CHASSIS = [0.088, 0.000, 0.401]` m
  - `HEAD_FX = 480.0`, `HEAD_CX = 320.0`, `HEAD_CY = 240.0`（`640x480`）
- **实测推荐云台角**：
  - **远距离扫场**：`pan = 2072`, `tilt = 2080 ~ 2150`
  - **近距俯视上帝视角（盯爪尖与物品）**：`pan = 2072 ~ 2100`, `tilt = 1852 ~ 1950`（`1852` 为最低俯视极限，可完整看到底盘前缘、纸盒与双臂抓取区）。

---

## 5. 右腕相机参数与夹取对齐经验

- **右腕内参 (`RWRIST_INTR_640`)**：`fx = fy = 396.0, cx = 320.0, cy = 240.0`
- **外参偏置 (`RWRIST_TX_CENTERED`)**：`[-0.0580, 0.0000, -0.0240]` m
- **夹爪夹心像素 (`PINCH_UVZ_640`)**：
  - `blue_cloth`: `(392, 378, 0.148)`、`white_paper`: `(370, 386, 0.145)`、`black_block`: `(368, 388, 0.145)`、`water_bottle`: `(370, 382, 0.150)`、`paper_cup`: `(356, 368, 0.150)`
  - 注意：右腕相机在夹爪左侧，左固定指尖约在 `u ≈ 315..335`，右指在右侧，因此物体中心对齐到 `u ≈ 360..390` 才能让双指骑跨物体两侧。

---

## 6. 已验证安全姿态、示教位姿与场景先验

- **观察 / 携行姿态**：
  - `OBS_A = [2038, 965, 3118, 2644, 2093]`，`CARRY_A = [2038, 980, 3098, 2560, 2093]`
  - `OBS_B = [1920, 1151, 3070, 2709, 2064]`，`CARRY_B = [1920, 1166, 3050, 2625, 2064]`
  - `TRACK_FWD_A = [2038, 965, 3118, 2335, 2093]`，`TRACK_NEAR_A = [2038, 965, 3118, 2480, 2093]`
- **实测示教抓取关键规律（重要）**：
  - 用户手动示教的纸盒上**蓝色抹布**精准落点：`ARM_A = [2055, 2720, 2126, 2364, 2093, 2011]`，对应 **`rkin_xyz = [0.1125, 0.0007, -0.204]`**。
  - **横向对准原则**：始终保持 **`y ≈ 0.0`（`J1 ≈ 2048` 笔直伸出）**，横向偏差一律通过全向底盘 `drive --dy` 纠正；禁止用 `J1` 大角度侧偏（会导致夹爪斜扭并产生俯视视差误判）。
  - **下降原则**：下探必须经过 `agent_ctrl.py` 的 3D 直线插补（每 `2.5 cm` 一段），避免单点关节跳变造成手臂先往前拱再下落。
- **固定投放区先验（机器人右侧，右转约 `-90°`）**：
  - `black_trash_bin`（黑色垃圾桶，高约 `27.5 cm`）：初始世界坐标约 `[0.14, -0.56]`
  - `blue_basket`（浅蓝篮筐，高约 `8.8 cm`）：初始世界坐标约 `[-0.24, -0.56]`
