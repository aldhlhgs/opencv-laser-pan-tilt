# 基于 OpenCV 的图形识别与激光指向定位系统 — 设计说明书（开源脱敏版）

> 本文档整理自智能制造专业课程设计说明书全文，已去除全部个人及院校身份信息，完整保留系统架构、选型计算、电路与脉冲协议、图像处理算法、薄板样条标定、闭环消隙控制及实测误差分析，配合项目源码可作为完整复现与二次开发参考。

---

## 第一章 绪论

### 1.1 工程背景与研究意义

在石料破碎等工业场景中，超限石块易堵塞进料口，需要液压破碎锤先予击碎；而机载传感器长期暴露于粉尘、泥水与冲击振动下寿命受限，因此需要从作业区外部采集视觉图像引导执行端对准目标。

本设计将该工程问题抽象并验证于可控桌面平台：以黑色 A4 底纸限定工作平面，以圆形、三角形、正方形与五角星四类几何纸片代表待选目标，以俯视相机同时观测目标与 650 nm 激光落点，驱动二自由度舵机云台完成视觉伺服闭环指向。

### 1.2 视觉伺服与目标识别方法

* **视觉伺服架构**：采用基于图像的眼在手外（Eye-to-Hand）视觉伺服。目标与激光落点共处于同一 A4 平面，相机在同一帧图像中同时测得两者像素位置，直接以像素偏差驱动局部雅可比修正，并用单应变换后的纸面物理距离判定是否锁定。
* **多特征目标分类**：小尺寸纸片受剪裁毛刺与局部遮挡影响，单纯依赖轮廓顶点数易误判。系统先由凸包实心度 $\sigma$ 与有效凹口数量 $N_{\mathrm{def}}$ 区分五角星，再比较轮廓对最小外接三角形、最小外接旋转矩形、最小外接圆的面积填充度区分其余三类形状。
* **单向消隙机制**：低精度舵机存在正反向齿轮间隙与静摩擦死区，从左右两侧逼近同一指令角会得到不同落点。系统让 12 点标定采样与实际闭环指向采用完全一致的**负侧预退单向进给**路径，消除换向带来的重复性偏差。

### 1.3 设计任务与技术指标

| 项目 | 设计与实测条件 |
| :--- | :--- |
| **工作区域** | 黑色哑光 A4 底纸（横放 `297 mm × 210 mm`） |
| **目标尺寸** | 建议约 `1 cm`（主测黄色纸片约 `1.5～1.6 cm`） |
| **锁定判断阈值** | 激光亮芯与目标形心纸面距离 $\le 1.20\text{ mm}$（支持 `--tolerance-mm` 调整） |
| **响应时间统计** | 从发出目标指令至程序确认 `LOCKED` 的全过程耗时（含转动、等待与微调） |

---

## 第二章 系统总体规划与开发环境

### 2.1 系统分工与四大难点

上位机负责图像采集、形状/光斑识别、TPS 角度预测与闭环修正；Arduino UNO R3 负责生成两路 50 Hz 硬件 PWM 与激光开关使能；双轴云台带动激光模组转动；俯视相机实时回传纸面反馈。实际调试需解决四类核心问题：

1. **斜射引起的非均匀位移**：云台位于纸面一侧，远端局部灵敏度可达 `14 mm/°`（`0.15°` 即对应 `2.1 mm`），因此必须在目标点附近实时求局部雅可比灵敏度。
2. **换向空行程与静摩擦死区**：低成本舵机（如 MG996R）反转存在啮合间隙，小角度增量易“原地不动”随后突然跳变；控制器据此监测实际位移并自适应加大退幅。
3. **高曝光红晕遮挡轮廓**：激光照射浅色纸片时外围粉红光晕面积可达 $20000\text{ px}^2$ 以上，容易拉偏质心或啃缺纸片边缘；系统先锁定照射前形心并独立定位高饱和白芯。
4. **图像采集与串口链路滞后**：最后一条角指令发出时画面仍在运动途中；程序按运动结束时间戳与链路延迟 $\tau_{\mathrm{lat}}$ 筛选新帧，并要求连续 3 帧散布满足稳态门槛。

![从取图到再次测量落点的信号路径](images/system-flow.png)

### 2.2 各环节信号传递与源码模块

| 信号路径 | 处理内容 |
| :--- | :--- |
| `纸面 → 摄像头` | 俯拍 `1920 × 1080` 图像，后台线程持续更新最新帧 |
| `摄像头 → 上位机` | 识别四类纸片形心与激光亮芯，经单应矩阵 $H$ 换算纸面毫米偏差 |
| `上位机 → 控制板` | 由薄板样条（TPS）预测初始角，经串口发送 `Y/P` 与 `L1/L0` 指令 |
| `控制板 → 执行机构` | Timer1 在 `D9/D10` 输出两路硬件 PWM，`D7` 控制激光通断 |
| `光斑 → 摄像头` | 光斑落于纸面后重新采样，闭环修正直至锁定或超限终止 |

| 源文件 | 核心入口函数 | 职责 |
| :--- | :--- | :--- |
| [main_laser_system.py](../main_laser_system.py) | `main()`、`start_targeting()`、`update_centering()` | 采帧线程、12 点 TPS 标定、串口舵机控制、闭环微调、试验日志 |
| [vision_shapes.py](../vision_shapes.py) | `auto_detect_black_a4()`、`detect_shapes_and_laser()` | A4 黑纸分割、单应变换、轮廓分类、红晕白芯提取与标注 |
| [arduino_controller.ino](../arduino_controller/arduino_controller.ino) | `setup()`、`loop()`、`parseCommand()` | 上电初始化 Timer1、解析串口指令、驱动 PWM 与 D7 |

### 2.3 开发环境与离线自检

* **运行环境**：Windows 10/11 + Python `3.12.10` + OpenCV `5.1.0.95` + NumPy `2.5.5` + pySerial `3.5`。
* **离线自检**：`python main_laser_system.py --self-test` 调用 `run_self_test()` 生成 12 组模拟样本验证 `PixelTPSModel.fit()` 与 `predict()`，通过输出 `V5自检通过`（预测角 `94.31°, 85.76°`）。

### 2.4 关键部件选型与采样/功率估算

完整物料见 [BOM.csv](../BOM.csv)。核心选型计算如下：

* **像素采样密度估算**：主测画面中 `297 mm` 黑纸长边约占 `1268 px`，平均采样密度约 $1268 / 297 \approx 4.27\text{ px/mm}$。`10 mm` 宽纸片约占 `43 px`，`1.20 mm` 锁定阈值约合 `5.1 px`，满足轮廓与亚毫米/毫米级偏差判别需求。
* **外部供电估算**：外部稳压电源额定功率 $5\text{ V} \times 5\text{ A} = 25\text{ W}$，独立供给两台 MG996R 舵机与 650 nm 激光支路，防止大启动电流拉垮电脑 USB 端口。

---

## 第三章 云台装配、电气连接与脉冲输出

### 3.1 机械结构与空间布置

![双轴云台 3D 装配参考](images/gimbal-3d.png)

![相机、双轴云台与纸面的空间关系及目标坐标](images/spatial-geometry.png)

1. **底座与偏航轴**：蓝色多功能支架固定在 `400 × 500 × 8 mm` PVC 底板上，下偏航舵机 `M1` 竖直安装，通过 25T 金属圆舵盘托起上部结构。
2. **俯仰轴与双侧支承**：上俯仰舵机 `M2` 水平安装，顶部 U 形架一侧接 `M2` 输出轴，另一侧由同轴副轴与轴承分担载荷，减小悬臂偏载。
3. **激光夹具与相机布置**：650 nm 激光模组用 12 mm 抱箍固定于 U 形架顶部；`1920 × 1080` 相机架设于纸面正上方约 `450 mm` 处，保证黑纸四角及周围少量桌面边界完整入镜。

| 云台与激光夹具实物 | Sensor Shield V5.0 扩展板端口 | 整机接线实物 |
| :---: | :---: | :---: |
| ![云台与激光模组](images/mount.jpg) | ![扩展板](images/shield.jpg) | ![系统接线实物](images/wiring.jpg) |

### 3.2 分路供电与电气原理图

![系统电气原理图](images/wiring-schematic.png)

* **电源隔离与共地**：拔掉 Sensor Shield V5.0 的 `SEL` 跳线，电脑 USB 仅负责逻辑与通信供电；外部 `5 V / 5 A` 电源正极一路进扩展板外接电源端子为舵机 `V` 供电，另一路经 `KCD1` 物理开关进 IRF520 模块 `VIN`；所有电源负极（GND）共地。
* **端口对应**：`D9 (OC1A)` 接偏航舵机 `S`，`D10 (OC1B)` 接俯仰舵机 `S`，`D7` 接 IRF520 的 `SIG`（高电平导通激光）。

### 3.3 舵机脉宽与 Timer1 定时计数计算

固件配置 ATmega328P 的 16 位 Timer1 为快速 PWM 模式 14（`WGM13:0 = 1110`），`CS11 = 1` 选择 8 分频：

$$f_{\mathrm{clk}} = \frac{16\text{ MHz}}{8} = 2\text{ MHz}, \quad \Delta t_{\mathrm{tick}} = \frac{1}{f_{\mathrm{clk}}} = 0.5\text{ }\mu\text{s}$$

写入 `ICR1 = 39999`，每周期包含 `40000` 个计数间隔，周期为 $(39999 + 1) \times 0.5\text{ }\mu\text{s} = 20000\text{ }\mu\text{s}$（`50 Hz`）。比较寄存器写入值按角度 $\theta$（度）换算：

$$\mathrm{OCR1x}(\theta) = \left\lfloor 1000 + \frac{\theta}{180.0} \times (5000 - 1000) + 0.5 \right\rfloor$$

* `0° / 90° / 180°` 分别对应 `1000 / 3000 / 5000` 个计数（`500 / 1500 / 2500 μs`）；
* 全程 `2000 μs` 划分为 `4000` 个计数间隔，**指令角度分辨率达 `0.045°`**；
* 固件限幅：偏航 `5°～175°`、俯仰 `15°～165°`；上位机进一步收窄至 `15°～165°` 与 `20°～160°`。

### 3.4 串口协议与关断安全条件

上下位机采用 **`115200 bps, 8N1`** ASCII 通信，每帧以 `\n` 结尾：

| 帧类型 | 上位机发送 | 下位机执行 | 下位机回传 |
| :--- | :--- | :--- | :--- |
| 角度驱动 | `Y<yaw> P<pitch>\n` | 限幅保护并刷新 `OCR1A` / `OCR1B` | `OK Y<yaw> P<pitch>\n` |
| 激光开启 | `L1\n` | `D7` 置高电平，导通 IRF520 | `LASER ON\n` |
| 激光关闭 | `L0\n` | `D7` 置低电平，关断 IRF520 | `LASER OFF\n` |
| 状态查询 | `?\n` | 返回最近一次限幅后的指令角 | `POS Y<yaw> P<pitch>\n` |
| 上电广播 | *(复位自动发送)* | Timer1 归中 `(90°, 90°)`，`D7 = HIGH` | `READY_0.5US Y90.00 P90.00\n` |

> [!CAUTION]
> 固件上电时 `D7` 默认置高电平，且 **没有串口断连自动关光保护**；实验结束或遇到异常时，必须先切断激光支路物理开关（KCD1）与外部 5 V 动力电源。

---

## 第四章 纸面标定、图形识别与光斑测量

### 4.1 四点单应变换建立毫米坐标

`auto_detect_black_a4()` 灰度化并高斯滤波后通过 Otsu 阈值分割与闭运算提取暗区，筛选面积大于全图 6% 的最大凸四边形；支持鼠标左键依次点选左上 `C0`、右上 `C1`、右下 `C2`、左下 `C3` 替代。横放 A4 纸对应物理坐标 `(0,0)`、`(297,0)`、`(297,210)`、`(0,210)` mm，`cv2.getPerspectiveTransform()` 生成 $3\times 3$ 单应矩阵 $H$：

$$s\begin{bmatrix} X_w \\ Y_w \\ 1 \end{bmatrix} = H \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}, \quad X_w = \frac{h_{11}u + h_{12}v + h_{13}}{h_{31}u + h_{32}v + 1}, \quad Y_w = \frac{h_{21}u + h_{22}v + h_{23}}{h_{31}u + h_{32}v + 1}$$

### 4.2 纸片掩膜分离流程

![形状分离二值掩膜](images/shape-mask.png)

在默认 HSV 范围 `(16, 70, 80) ~ (158, 255, 255)` 下，`detect_shapes_and_laser()` 依次执行：
1. **裁剪工作区**：按 `quad` 裁剪并向中心收缩至 `98.4%` 排除白边干扰；
2. **先定光斑再去光晕**：先调用 `detect_laser_nuedc()` 提取红晕与高饱和白芯；
3. **局部背景估计**：将图像降采样后用中值滤波 + 高斯滤波估计黑底局部光照 `bg`，放大后求 B/G/R 三通道增量，合并非红通道增亮区与 HSV 候选区；
4. **扣除激光干扰与形态学滤波**：扣除激光全光斑及邻近低饱和白芯膨胀区，经 `3×3` 开运算与 `5×5` 闭运算后，筛选面积在 `110～25000 px²` 且内外环对比度差 $\ge 28$ 的轮廓。

### 4.3 形状判别与形心计算

对每条合格轮廓（`minAreaRect` 短长边比 $\ge 0.52$），计算实心度 $\sigma = S / S_{\mathrm{hull}}$、有效凹缺陷数 $N_{\mathrm{def}}$（深度 $d_j > 0.10\sqrt{S/\pi}$）以及三种最小外接几何图形的面积填充度：

$$f_{\mathrm{tri}} = \frac{S}{S_{\mathrm{tri}}}, \quad f_{\mathrm{rect}} = \frac{S}{S_{\mathrm{rect}}}, \quad f_{\mathrm{circ}} = \frac{S}{S_{\mathrm{circ}}}$$

* **五角星判据**：$\sigma < 0.85$ 且（$N_{\mathrm{def}} \ge 3$ 或 $\max(f_{\mathrm{tri}}, f_{\mathrm{rect}}, f_{\mathrm{circ}}) < 0.80$）；
* **其余三类**：取 $\{f_{\mathrm{tri}}, f_{\mathrm{rect}}, f_{\mathrm{circ}}\}$ 中填充度最大者对应的类别；
* **形心坐标**：由 `cv2.moments()` 计算 $(u_c, v_c) = (M_{10}/M_{00}, M_{01}/M_{00})$。

| 选取位置（实拍回放帧） | 实心度 $\sigma$ | 有效凹口 $N_{\mathrm{def}}$ | $f_{\mathrm{tri}}$ | $f_{\mathrm{rect}}$ | $f_{\mathrm{circ}}$ | 判别结果 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 上方黄色纸片 | 0.968 | 0 | **0.940** | 0.563 | 0.484 | 三角形 |
| 下方斜放纸片 | 0.980 | 0 | 0.528 | **0.959** | 0.681 | 正方形 |
| 左上黄色纸片 | 0.988 | 0 | 0.601 | 0.784 | **0.920** | 圆形 |
| 下方黄色星形 | 0.652 | 5 | 0.375 | 0.468 | 0.505 | 五角星 |

![实机完整画面及锁定结果](images/recognition.png)

### 4.4 强光晕下的亮芯定位与形心保持

![强光晕亮芯提取与形心保持](images/halo.png)

1. `detect_laser_nuedc()` 分离蓝/绿/红通道并结合红色相提取红晕区，再搜索高饱和白芯（过曝核心 $\ge 4\text{ px}$，普通亮芯 $\ge 5\text{ px}$）；
2. 若最大亮块面积不足次大块的 `5` 倍则弃用候选，存在多个不可消歧亮芯时本帧不报落点，弱光斑则对高能量区间做加权质心；
3. `CleanShapeMemory.update()` 在光斑距纸片形心不足 `95 px` 时冻结照射前保存的形心与轮廓，防止受光变形（如正方形缺角被误判为五角星）拉偏目标。

---

## 第五章 双轴标定、闭环修正与数值跟算

### 5.1 薄板样条（TPS）双轴映射模型

将实测像素坐标去均值并按统一尺度归一化为 $\tilde{p} = (\tilde{u}, \tilde{v})^\mathsf{T} = (p - \bar{p})/s_p$，采用正则化系数 $\lambda = 1.5\times 10^{-4}$ 与薄板样条径向基函数 $\phi(r) = r^2 \ln(r^2)$ 分别拟合偏航与俯仰指令角：

$$\theta(\tilde{u}, \tilde{v}) = a_0 + a_1 \tilde{u} + a_2 \tilde{v} + \sum_{k=1}^{N} w_k \, \phi(\|\tilde{p} - \tilde{p}_k\|_2)$$

通过合并约束 $\sum w_k = \sum w_k \tilde{u}_k = \sum w_k \tilde{v}_k = 0$，由 `np.linalg.lstsq()` 求解 $(N+3)\times(N+3)$ 线性方程组，实现从任意像素 $(u, v)$ 到初始指令角 $(\theta_y, \theta_p)$ 的平滑逆映射。

### 5.2 自动 12 点预退标定流程

按 `b` 键触发 `run_preload_12pt_calibration()`：
1. 确认中心光点有效；
2. 双轴分别试转 $\pm 6^\circ$ 估算像素灵敏度（$\text{px}/^\circ$），按黑纸宽高 `34% / 35%` 换算安全扫描跨度（偏航限制 `5.5°～20°`，俯仰限制 `5.5°～14°`）；
3. 偏航 `3` 列 × 俯仰 `4` 行逐点执行**负侧单向预退接近**并测得系统反馈延迟 $\tau_{\mathrm{lat}}$（实测约 `0.32～0.35 s`）；
4. 连续 3 帧极差 $< 1.8\text{ px}$ 时取中位数作为稳态读数，拟合后写入本地 `calibration.json`。

![12 点标定采样分布与凸包范围](images/tps-calibration.png)

### 5.3 粗定位加减速与微预退割线闭环修正

![视觉伺服闭环控制算法流程图](images/control-loop.png)

* **粗定位路径规划**（`_worker()` 周期 `10 ms`）：巡航速度上限 $v_{\max}=1.15^\circ/10\text{ ms}$，加速度 $a=0.16^\circ/(10\text{ ms})^2$，末段先退至负侧 `2.0°`（停顿 `80 ms`）再以 `0.15°/10 ms` 恒速单向进给。
* **局部雅可比计算**（`_tps_spot_jacobian()`）：在目标像素 $p_t$ 邻域取步长 $\epsilon = 6.0\text{ px}$ 做中心差分求 $J = \partial p / \partial \theta$，解算几何角增量 $d_{\mathrm{geom}} = J^{-1}(p_t - p_m)$。
* **自适应破静摩擦退幅**：微调预退基量为 `1.30°`（需反向时相对当前位至少退 `1.45°`，停顿 `45 ms`）；若监测到上步指令移动不足，退幅自动增加 `0.35°`（上限 `2.20°`）。
* **单轴锁死与跨靶割线求根**：一轴偏差已 $\le 0.45\text{ mm}$ 且另一轴 $> 0.65\text{ mm}$ 时仅调后者；前后两步修正变号过头时，按误差绝对值反比在 $[0.04, 0.88]$ 限幅内一维割线插值：

$$w_i = \mathrm{clip}\!\left(\frac{|d_{\mathrm{geom},i}^{(k)}|}{|d_{\mathrm{geom},i}^{(k-1)}| + |d_{\mathrm{geom},i}^{(k)}|},\; 0.04,\; 0.88\right), \quad \theta_i^{(k+1)} = \theta_i^{(k)} + w_i\left(\theta_i^{(k-1)} - \theta_i^{(k)}\right)$$

* **在线前馈更新**：在标定凸包内锁定时，若终角与 TPS 预测角之差未超 `±15°`，更新前馈零偏 $b_{\mathrm{ff}} \leftarrow 0.4\,b_{\mathrm{ff}} + 0.6(\theta_{\mathrm{final}} - \theta_{\mathrm{TPS}})$。

### 5.4 五角星指向数值跟算实例

以实机日志中第 994 条五角星指向（对应图 `tps-calibration.png` 中的目标 `T`）为例：
1. **目标形心**：原图坐标 `(953.584, 430.133) px`，经 `pixel_to_mm()` 映射至 `(167.2736, 84.5265) mm`；
2. **指令计算**：`PixelTPSModel.predict()` 给出 `(82.775°, 42.159°)`，叠加在线前馈偏置后下发 `Y83.04 P42.22`，下位机 `angleToTicks()` 输出 `2845` 与 `1938` 计数（脉宽 `1422.5 μs` 与 `969.0 μs`）；
3. **落点与偏差**：等稳后三帧中位 `spot_px = (954.09, 426.31) px`，经同一矩阵 $H$ 换算为 `(167.3316, 83.6950) mm`，纸面偏移 `(+0.0580, -0.8315) mm`，直线距离 $\sqrt{0.0580^2 + 0.8315^2} = 0.834\text{ mm} < 1.20\text{ mm}$，**第 0 步即直接锁定**（总耗时 `0.983 s`）。

### 5.5 源码功能快速索引

| 模块 | 检查内容 | 关键函数 |
| :--- | :--- | :--- |
| `main_laser_system.py` | 启动与采帧 | `main()`、`scan_cameras()`、`LatestFrameGrabber.start()` / `read_latest()` |
| `main_laser_system.py` | 串口与轨迹控制 | `PreloadAntiBacklashServo.connect()` / `_worker()` / `set_target()` / `close()` |
| `main_laser_system.py` | 12 点标定与存取 | `run_preload_12pt_calibration()`、`wait_settled_laser_point()`、`PixelTPSModel`、`save_calib()` / `load_calib()` |
| `main_laser_system.py` | 选点与闭环修正 | `CleanShapeMemory.update()`、`start_targeting()`、`_tps_spot_jacobian()`、`update_centering()` |
| `vision_shapes.py` | 纸面与目标测量 | `auto_detect_black_a4()`、`compute_perspective_matrix()`、`pixel_to_mm()`、`detect_shapes_and_laser()`、`classify_contour()`、`detect_laser_nuedc()` |
| `arduino_controller.ino` | 硬件脉冲输出 | `setup()`、`loop()`、`parseCommand()`、`moveServos()`、`angleToTicks()` |

---

## 第六章 实机指向试验与误差分析

### 6.1 MG996R 重复定位与 0.15° 微步死区测试

在 `5 V / 5 A` 独立供电下，对两台 MG996R 进行重复性与连续 `0.15°` 增量响应测试：

| 诊断项目 | 纸面实测响应 (mm) | 现象结论 |
| :--- | :--- | :--- |
| 同向返回 `(97.83°, 51.52°)` 6 次 | 最大点间距离 **1.85 mm** | 横向极差 `1.00 mm`，纵向极差 `1.83 mm`，机械本身存在 ~1.85 mm 散差 |
| 偏航直接微步 (+0.15°) | `0.02, 0.11, 1.67, 0.94` | 前两步受间隙与静摩擦影响几乎不动，第 3 步突然跨过 `1.67 mm` |
| 俯仰直接微步 (+0.15°) | `0.03, 0.00, 0.01, 0.18` | 连续 4 次指令累计移动均未超 `0.18 mm`，死区显著 |
| 俯仰单向预退接近微步 | `1.56, 1.16, 0.10, 1.77` | 引入预退后多数步进可产生有效位移，仍伴随波动，故必须闭环实测每步落点 |

### 6.2 控制策略对比、主测 10 目标与补充复测

* **策略对比**：早期原位微调锁定率 `63.6% (7/11)`、平均 `12.55` 步、平均耗时 `7.38 s`；现行**微预退 + 割线修正**锁定率 **`100.0% (10/10)`**、平均 **`2.30` 步**、平均耗时 **`2.71 s`**（中位数 `2.40 s`），首次均值偏差 `4.812 mm` 降至 **`0.652 mm`**（降幅 `86.5%`），最大锁定偏差 `1.112 mm`。
* **内插 vs 外推**：`8` 个标定凸包内插点首次均值偏差 `2.986 mm`（中位微调 `2` 步）；`2` 个边缘外推点首次偏差分别达 `6.789 mm` 和 `17.440 mm`，闭环收敛后终值均降至 `0.6 mm` 以下。
* **两批复测（共 45 次）**：`22/22` 锁定（均值 `0.729 mm`，中位 `2.13 s`）与 `23/23` 锁定（均值 `0.710 mm`，中位 `1.55 s`）。
* **连续调试期故障归因**：`186` 次含调试改参的连续记录中 `159` 次锁定（`85.5%`，均值 `0.730 mm`），`27` 次未锁定中有 `24` 次为 `FAILED: no settled feedback`（多由低照度大光晕、反光抖动或画面延迟导致），`2` 次 `axis limit`，`1` 次 `residual error`。

---

## 第七章 结论与参考文献

本系统针对 `0.045°` 定时器指令分辨率与 MG996R 舵机实测 `0.15°` 微步死区之间的矛盾，通过单向预退消隙、12 点 TPS 映射、照射前形心冻结与局部雅可比割线闭环，实现了稳定在 `1.20 mm` 阈值内的桌面激光指向。后续若向三维石块击打扩展，需补充相机内参去畸变、目标表面高度/倾角测量及三维坐标转换。

### 参考文献

1. Chaumette F, Hutchinson S. *Visual Servo Control, Part I: Basic Approaches* [J]. IEEE Robotics & Automation Magazine, 2006, 13(4): 82–90.
2. Kaehler A, Bradski G. *Learning OpenCV 3: Computer Vision in C++ with the OpenCV Library* [M]. Sebastopol: O'Reilly Media, 2016.
3. Microchip Technology Inc. *ATmega328P 8-bit AVR Microcontroller with 32K Bytes In-System Programmable Flash Datasheet* [R]. Chandler: Microchip, 2018.
4. Hartley R, Zisserman A. *Multiple View Geometry in Computer Vision* (2nd ed.) [M]. Cambridge: Cambridge University Press, 2004.
5. Bookstein F L. *Principal Warps: Thin-Plate Splines and the Decomposition of Deformations* [J]. IEEE Transactions on Pattern Analysis and Machine Intelligence, 1989, 11(6): 567–585.
6. U.S. Food and Drug Administration. *Frequently Asked Questions About Lasers* [EB/OL]. https://www.fda.gov/radiation-emitting-products/laser-products-and-instruments/frequently-asked-questions-about-lasers
