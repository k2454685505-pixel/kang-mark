# 视觉跟踪（任意视觉中心物体视觉跟随）

本项目实现以下流程：
1. **视觉检测**：ORBBEC D305 相机实时检测画面视觉中心物体，输出其 3D 坐标（相机坐标系）。
2. **坐标转换**：通过手眼标定矩阵，将相机坐标转换到 UR3 基坐标系。
3. **目标规划**：目标位置 = 物体位置向后偏移 15 cm。
4. **运动控制**：通过逆运动学得到关节角，并通过 MIT 模式思想（位置-速度-力矩混合参数）驱动机械臂。

> 默认集成了 **Mock 模式**（当未安装 ORBBEC SDK 或 UR RTDE 库时可运行流程验证）。

## 操作方式

- **按住 `g`**：机械臂持续跟随物体。
- **松开 `g`**：停止跟随，保持当前位置。
- **按 `q`**：退出程序。

## 项目结构

```text
.
├── config/
│   └── handeye_calibration.yaml
├── src/
│   ├── main.py
│   ├── config.py
│   ├── planner.py
│   ├── robot/
│   │   └── ur3_mit_controller.py
│   ├── utils/
│   │   ├── keyboard_control.py
│   │   └── transform.py
│   └── vision/
│       └── orbbec_tracker.py
└── requirements.txt
```

## 安装

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

若使用实机：
- 安装 ORBBEC Python SDK（`pyorbbecsdk`）。
- 安装 UR RTDE Python 库（`ur-rtde`，通常提供 `rtde_control` 与 `rtde_receive`）。

## 配置

编辑 `config/handeye_calibration.yaml`：
- `camera_to_base`: 手眼标定 4x4 矩阵。
- `backward_offset_m`: 后向偏移（默认 0.15 m）。
- `backward_axis_in_base`: 后向方向（如 `-x`）。
- `ur3_ip`: UR3 控制器 IP。

## 运行

```bash
python src/main.py --config config/handeye_calibration.yaml
```

## MIT 模式说明

UR3 在常规 RTDE 通道下以 `servoJ` 等接口为主。本项目将 MIT 控制参数抽象为：
- `q`: 目标关节位置
- `qd`: 目标关节速度
- `tau_ff`: 前馈力矩（预留扩展）

若后续接入支持低层力矩接口的控制栈，可直接利用 `tau_ff` 字段实现完整混合控制。
