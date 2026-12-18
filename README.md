# OpenCV 双轴云台激光指向系统

[![Offline Tests](https://github.com/aldhlhgs/opencv-laser-pan-tilt/actions/workflows/test.yml/badge.svg)](https://github.com/aldhlhgs/opencv-laser-pan-tilt/actions/workflows/test.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

智能制造专业课程设计开源项目。系统利用单台俯视高清相机识别深色 A4 底纸上的 **圆形、三角形、正方形与五角星**，驱动双轴舵机云台将 650 nm 激光精准指向并锁定在目标形心附近。

**专为低成本、较低精度、较大死区与回差的执行器设计**：项目针对 **MG996R** 等常规位置型舵机（实测同向重复定位散差达 `1.85 mm`、`0.15°` 微步指令下常出现静摩擦死区不动）进行了全链路算法补偿，无需昂贵数字舵机或编码器闭环，即可在默认 `1.20 mm` 阈值内实现 **100% 锁定**（均值偏差 `0.652 mm`）。

![实机识别四类纸片并锁定五角星](docs/images/recognition.png)

> 图中青色边框为单应变换标定的 A4 黑纸工作区（`297 × 210 mm`），橙色多边形为 12 点标定覆盖凸包，红色十字为目标形心，黄色圆圈为当前检测到的激光亮芯。

> [!WARNING]
> **通电前请务必先阅读 [装配、接线与安全说明](docs/hardware.md)！**
> 固件上电复位时 `D7` 默认输出高电平；串口连接、手动微调及标定过程均可能点亮激光，且 **固件没有串口断连自动关光保护**。请始终保持激光支路物理开关（`KCD1`）处于断开状态，直至完成接线核对、舵机 90° 归中与机械限位检查，并在封闭、无反光的桌面环境中开展实验。

---

## 为什么这套方案能驯服 MG996R 等大死区舵机？

直接用开环标定或常规 PID 驱动 **MG996R** 这类低精度塑料/金属齿舵机时，往往会卡在两个物理极限上：**齿轮换向空行程（回差约 6 mm）** 与 **小角度静摩擦死区（连续 4 次 `+0.15°` 俯仰增量仍移动不足 `0.18 mm`）**。本项目从下位机到视觉闭环做了四层针对性设计：

1. **16 位 Timer1 硬件精细脉宽（`0.045°` 分辨率）**：跳过 Arduino 默认 `Servo.h` 约 `0.5°～1°` 抖动限制，用 ATmega328P Timer1（8 分频，`0.5 μs/tick`）直接输出无抖动 50 Hz PWM。
2. **全程同向预退消隙（Preload Anti-Backlash）**：12 点空纸标定与实际打靶粗定位采用 **完全一致的 `-1.6° ~ -2.0°` 负侧预退 + `0.15°/10ms` 单向慢推收尾**，让齿轮齿面始终在同一侧啮合。
3. **12 点薄板样条（TPS）+ 局部雅可比 + 自适应破静摩擦退幅**：
   * 在目标附近以 `±6.0 px` 中心差分估算局部斜射灵敏度 $J = \partial p / \partial \theta$；
   * 每步微调固定负侧预退 `1.30°～1.45°`（停顿 `45 ms`），若检测到上步指令几乎未引起实际移动，退幅自动每次增加 `0.35°`（最高 `2.20°`）以冲破静摩擦死区；
   * 单轴误差 $\le 0.45\text{ mm}$ 时锁定该轴避免扰动，过头变号时启用一维割线插值收敛。
4. **强光晕白芯隔离与形心冻结**：利用红晕包围 + 高饱和白芯筛除反光鬼影；当激光接近形心不足 `95 px` 时自动冻结照射前干净轮廓的形心，防止目标变形导致误差跳变。

| 信号闭环路径 | 空间几何与纸面坐标系 |
| :---: | :---: |
| ![信号闭环路径](docs/images/system-flow.png) | ![空间几何与纸面坐标系](docs/images/spatial-geometry.png) |

<details>
<summary>点击展开：视觉伺服闭环修正流程图（update_centering）</summary>

![视觉伺服闭环控制算法流程图](docs/images/control-loop.png)

</details>

---

## 硬件清单、3D 模型与原理图

项目硬件全部采用常见开源电子模块与市售金属云台件（无定制 3D 打印门槛），并附带 SolidWorks 完整装配体（内含嵌入式虚拟零件，可直接独立打开）：

* **物料清单**：[BOM.csv](BOM.csv)（主控、扩展板、MG996R 舵机、云台支架、12 mm 抱箍、650 nm 激光器、IRF520、KCD1 开关、5 V 5 A 电源等 19 项）
* **3D 装配体**：[二自由度多功能云台及舵机.SLDASM](hardware/cad/二自由度多功能云台及舵机.SLDASM)（SolidWorks 装配文件，无外部零件依赖）
* **详细装配与协议**：[docs/hardware.md](docs/hardware.md)（含 **舵机 90° 机械归中装盘步骤**、Timer1 脉宽推导与串口通信帧格式）

| 双轴云台 3D 模型 | 系统电气原理图 |
| :---: | :---: |
| ![双轴云台 3D 装配参考](docs/images/gimbal-3d.png) | ![系统电气原理图](docs/images/wiring-schematic.png) |

---

## 快速离线体验（无需连接任何硬件）

运行环境要求 **Windows 10/11 + Python 3.12 + PowerShell**（已测试版本：`Python 3.12.10`、`OpenCV 5.1.0.95`、`NumPy 2.5.5`、`pySerial 3.5`）。克隆仓库后即可直接运行离线算法验证：

```powershell
git clone https://github.com/aldhlhgs/opencv-laser-pan-tilt.git
cd opencv-laser-pan-tilt
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt

# 1. 验证 12 点消隙 TPS 拟合与预测（RMSE = 0.0001 px）
.\.venv\Scripts\python.exe main_laser_system.py --self-test

# 2. 运行合成场景图形识别与光斑定位演示（无 GUI 环境加 --headless）
.\.venv\Scripts\python.exe vision_shapes.py --demo

# 3. 运行 24 项离线单元测试（标定持久化、采样稳定性、强光晕/多色测量）
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

> 平台说明：`main_laser_system.py` 使用了 Windows 标准库 `msvcrt` 辅助快捷键读取，实机主程序仅支持 Windows；视觉核心模块 `vision_shapes.py` 可跨平台独立运行。

---

## 从零搭建与上机操作总览

1. **机械归中与装配**：先只烧录固件让两只 MG996R 通电转到中位 `Y90.00 P90.00`，断电后再拧紧 25T 舵盘与 U 形架，使中位大致指向黑纸中心（详见 [hardware.md](docs/hardware.md)）。
2. **接线与供电隔离**：拔掉 Sensor Shield V5.0 上的 `SEL` 跳线；外部 `5 V / 5 A` 稳压电源独立给舵机及经 `KCD1` 开关后的 `IRF520` 供电，与 UNO 共地。
3. **烧录下位机固件**：用 Arduino IDE 直接上传 [arduino_controller.ino](arduino_controller/arduino_controller.ino)（**无需任何第三方库**），在串口监视器发送 `?` 收到 `POS Y90.00 P90.00` 后关闭监视器。
4. **启动与标定指向**：运行 `.\.venv\Scripts\python.exe main_laser_system.py --tolerance-mm 1.20`，在英文输入法下单击预览窗口按顺序操作（完整清单与排错见 [docs/operation.md](docs/operation.md)）：
   * **`c`**：切换摄像头直到整张横放 A4 黑纸入镜；
   * **`z`**（或鼠标左键点左上→右上→右下→左下四角）：建立纸面毫米坐标（显示 `A4:OK`）；
   * **`l`** 开光 + **`w/s/a/d`** 把红点移至黑纸中心 + **`b`**：自动执行 12 点预退消隙 TPS 标定；
   * **`l`** 关光摆上纸片 + **`x`** 刷新轮廓（必要时按 **`t`** 打开 `HSV Mask` 检查）；
   * **`1`~`4`**（按类指向圆/三角/方/星）、**`5`**（全图巡检）或 **鼠标右键**（指选中纸片形心）。

---

## 实测对比与技术文档导航

| 控制策略（MG996R 实机，阈值 1.20 mm） | 锁定率 | 平均微调步数 | 平均耗时 | 锁定均值偏差 |
| :--- | :---: | :---: | :---: | :---: |
| 早期原位直接微调 | 63.6% (7/11) | 12.55 步 | 7.38 s | — |
| **微预退 + 局部雅可比割线闭环（现行）** | **100.0% (10/10)** | **2.30 步** | **2.71 s** | **0.652 mm** |

两批补充复测共 45 次指向同样实现 **100% 锁定**（`22/22` 均值 `0.729 mm`、`23/23` 均值 `0.710 mm`）。

### 仓库目录与文档索引

```text
opencv-laser-pan-tilt/
├── main_laser_system.py                  # 上位机主控：线程采帧、12 点 TPS、消隙舵机控制、闭环微调
├── vision_shapes.py                      # 视觉算法：黑纸定位、单应变换、形状分类、亮芯提取
├── arduino_controller/
│   └── arduino_controller.ino            # Arduino UNO R3 固件（Timer1 硬件 PWM + 串口协议）
├── hardware/cad/
│   └── 二自由度多功能云台及舵机.SLDASM       # SolidWorks 3D 装配体模型（含嵌入式虚拟零件）
├── tests/                                # 24 项离线单元测试（CI 自动执行）
├── docs/
│   ├── design-manual.md                  # 完整技术设计说明书（原理、公式推导、源码索引、误差分析）
│   ├── hardware.md                       # 机械装配、90° 归中、电路原理图与串口协议
│   ├── operation.md                      # 上机操作清单、快捷键速查与常见故障排查
│   ├── results.md                        # MG996R 诊断数据、对比试验与工程限制
│   └── images/                           # 原理框图、3D 渲染、接线原理图与实机图
├── BOM.csv                               # 19 项完整零件物料表
├── requirements.txt                      # Python 依赖清单
├── CONTRIBUTING.md                       # 贡献指南与离线测试说明
└── LICENSE                               # MIT 开源许可证
```

---

## 开源许可与参与贡献

* 源码与文档遵循 [MIT License](LICENSE) 开源；欢迎参考 [CONTRIBUTING.md](CONTRIBUTING.md) 提交 Issue 或 Pull Request。
* 仓库不包含个人实机标定参数 `calibration.json` 与试验日志，首次在你的硬件平台上运行需先按 [操作指南](docs/operation.md) 完成 12 点空纸标定。
