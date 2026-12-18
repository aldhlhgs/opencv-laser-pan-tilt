# OpenCV 双轴云台激光指向系统

智能制造专业课程设计开源项目。系统通过一台俯视高清相机识别深色 A4 底纸上的圆形、三角形、正方形与五角星，结合 **12 点单向预退消隙 + 薄板样条（TPS）插值** 估算双轴舵机初始角，再基于图像视觉反馈完成局部雅可比与微预退割线闭环修正，最终将 650 nm 激光落点稳定锁定在目标形心附近。

![实机识别四类纸片并锁定五角星](docs/images/recognition.png)

> 图中青色边框为透视标定的 A4 黑纸工作区，橙色多边形为 12 点标定覆盖凸包，红色十字为目标纸片形心，黄色圆圈为当前检测到的激光亮芯。

> [!WARNING]
> **通电前请先阅读 [装配与接线安全说明](docs/hardware.md)。**
> 固件上电复位时 `D7` 会置高电平；串口连接、手动操作及标定过程均可能点亮激光，且 **固件没有断连自动关光保护**。请务必保持激光支路物理开关处于断开状态，直至完成接线核对与机械限位检查，并在封闭、无反光桌面环境中开展实验。

---

## 系统原理与空间几何

系统采用“相机俯视共面测量 + 侧向斜射双轴执行”的眼在手外（Eye-to-Hand）视觉伺服架构，并通过纸面四点单应变换（Homography）统一像素坐标与毫米尺度：

| 信号闭环路径 | 空间几何与纸面坐标系 |
| :---: | :---: |
| ![信号闭环路径](docs/images/system-flow.png) | ![空间几何与纸面坐标系](docs/images/spatial-geometry.png) |

### 核心特点

- **强光晕抗干扰测量**：分离红晕包围区与高饱和白芯，先保存照射前形心（95 px 屏蔽区内冻结受光变形轮廓），防止目标因局部亮斑而中心漂移。
- **齿轮消隙与静摩擦突破**：针对低成本 MG996R 舵机存在约 1.8 mm 重复性散差与 0.15° 微步死区的问题，在标定采样、粗定位末段与闭环微调中统一采用 **单向负侧预退接近 + 停滞自适应递增退幅（1.45°～2.20°）**。
- **高精度硬件 PWM**：Arduino UNO R3 基于 16 位 Timer1（8 分频，2 MHz 计数频率）输出 50 Hz 舵机脉冲，计数间隔 `0.5 μs`，对应指令角度分辨率 `0.045°`。
- **可离线验证**：核心 TPS 拟合与强光晕/多色目标测量均配备独立离线自检与单元测试，无需接相机或单片机即可先跑通算法验证。

---

## 快速离线体验（无需硬件）

运行环境要求 **Windows 10/11 + Python 3.12 + PowerShell**（已测试版本：`Python 3.12.10`、`OpenCV 5.1.0.95`、`NumPy 2.5.5`、`pySerial 3.5`）。以下命令无需连接相机、Arduino 或激光器：

```powershell
git clone https://github.com/aldhlhgs/opencv-laser-pan-tilt.git
cd opencv-laser-pan-tilt
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt

# 1. 验证 12 点 TPS 标定模型拟合与预测
.\.venv\Scripts\python.exe main_laser_system.py --self-test

# 2. 运行合成场景图形与激光光斑识别演示（无 GUI 环境可加 --headless）
.\.venv\Scripts\python.exe vision_shapes.py --demo

# 3. 运行 24 项离线标定与视觉单元测试
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

---

## 仓库结构与搭建顺序

```text
opencv-laser-pan-tilt/
├── main_laser_system.py          # 上位机主程序：采帧线程、12 点 TPS 标定、串口舵机控制、闭环修正
├── vision_shapes.py              # 视觉模块：黑纸检测、形状分类、光晕亮芯提取、图像标注
├── arduino_controller/
│   └── arduino_controller.ino    # 下位机固件：串口指令解析、Timer1 双路硬件 PWM、D7 激光开关
├── tests/                        # 24 项离线单元测试（标定持久化、采样稳定性、光晕测量）
├── docs/
│   ├── hardware.md               # 3D 装配、实物接线、引脚定义、Timer1 脉宽与串口协议
│   ├── operation.md              # 从启动到锁定的完整操作清单、按键说明与故障排查
│   ├── results.md                # 重复性测试、控制策略对比、实测数据与已知限制
│   └── images/                   # 原理框图、3D 模型图、实物接线照与识别效果图
├── BOM.csv                       # 完整物料与零件清单（Bill of Materials）
├── requirements.txt              # Python 依赖清单
├── CONTRIBUTING.md               # 贡献指南与离线测试说明
└── LICENSE                       # MIT 开源许可证
```

### 上机搭建 4 步走

1. **备料与装配**：对照 [物料清单 BOM.csv](BOM.csv) 与 [装配与接线说明](docs/hardware.md) 完成云台组装、外接 5 V 电源隔离及共地连接。
2. **烧录固件**：用 Arduino IDE 将 [arduino_controller.ino](arduino_controller/arduino_controller.ino) 上传至 Arduino UNO R3，通过串口监视器验证 `?` 应答后关闭监视器。
3. **标定与识别**：按 [标定与操作指南](docs/operation.md) 依次完成黑纸四角框定（`z`）、空纸 12 点自动标定（`b`）、关光摆纸片与掩膜核查（`l`/`x`/`t`）及目标指向（`1`~`5` 或鼠标右键）。
4. **评估与排错**：参考 [实测结果与已知限制](docs/results.md) 区分视觉误检、外推偏差与执行机构死区问题。

---

## 实测指标概览

在默认锁定阈值 **1.20 mm**（可通过 `--tolerance-mm` 调整）下：

| 测试批次 | 样本数 | 锁定率 | 首次均值偏差 | 锁定均值偏差 | 最大锁定偏差 | 耗时均值 / 中位数 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 主测（预退 + 割线闭环） | 10 | **100%** (10/10) | 4.812 mm | **0.652 mm** | 1.112 mm | 2.71 s / 2.40 s |
| 补充复测 Batch 1 | 22 | **100%** (22/22) | — | **0.729 mm** | 1.119 mm | 2.64 s / 2.13 s |
| 补充复测 Batch 2 | 23 | **100%** (23/23) | — | **0.710 mm** | 1.182 mm | 1.72 s / 1.55 s |

---

## 开源许可

本项目代码及文档基于 [MIT License](LICENSE) 开源。仓库不包含个人标定文件 `calibration.json` 与实机试验日志，首次在你的桌面平台运行时需先按指南完成 12 点采点标定。
