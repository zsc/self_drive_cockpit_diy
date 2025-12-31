# Chapter 9：纯视觉感知 (Pure Vision Perception)

## 1. 开篇段落

在 7V（7 摄像头）纯视觉架构中，感知模块不仅是车辆的“眼睛”，更是它的“视觉皮层”。不同于激光雷达（LiDAR）直接提供精确的 3D 点云（ToF 物理测量），纯视觉方案本质上是在解决一个**病态问题（Ill-posed Problem）**：试图从二维像素推断三维世界。

本章将深入解构当前工业界主流的 **BEV (Bird's Eye View) + Transformer/CNN** 架构。我们将学习如何利用 **Swin Transformer** 提取特征，通过 **LSS (Lift-Splat-Shoot)** 或 **BEVFormer** 机制完成视锥变换，构建 **Occupancy Network (占用网络)** 以处理通用障碍物，最终在 **NVIDIA Orin** 平台上通过 TensorRT 实现 $<50ms$ 的端到端推理。

> **学习目标**：
> 1.  掌握 7V 图像到 BEV 空间的变换原理（LSS 与 Attention 机制）。
> 2.  理解多任务头（Head）的设计：3D 检测、车道线分割与 Occupancy。
> 3.  学会处理多相机时序融合（Temporal Fusion）以解决遮挡和测速问题。
> 4.  掌握在 Orin 上部署大模型的核心优化技巧（FP16、算子融合、显存管理）。

---

## 2. 7V 感知架构详解

### 2.1 数据流全景图

在 DIY 项目中，推荐采用**模块化端到端（Modular End-to-End）**的设计思路。感知模型输出结构化数据，而非直接输出控制指令。

```ascii
[CAM_FRONT_WIDE] [CAM_FRONT_NARROW] [CAM_REAR] [CAM_L/R_FRONT] [CAM_L/R_REAR] (7V)
       |                 |              |            |              |
       v                 v              v            v              v
+-----------------------------------------------------------------------+
|  1. Image Backbone (Shared) - e.g., ResNet50 / Swin-T / EfficientNet  |
|     output: Multiscale Features (FPN: stride 8, 16, 32)               |
+-----------------------------------------------------------------------+
                                   |
                                   v
+-----------------------------------------------------------------------+
|  2. View Transformation (2D -> 3D)                                    |
|     Option A: LSS (Depth Estimation -> Point Cloud -> Voxel Pooling)  |
|     Option B: Transformer (Learnable Queries <-> Image Cross Attn)    |
+-----------------------------------------------------------------------+
                                   |
                     (BEV Feature Map @ t)
                                   + <--- (History BEV @ t-1, t-2...)
                                   |      (Ego-Motion Alignment)
                                   v
+-----------------------------------------------------------------------+
|  3. Temporal Fusion & BEV Encoder (e.g., ResNet Blocks / FFN)         |
+-----------------------------------------------------------------------+
                                   |
                  +----------------+----------------+
                  |                |                |
                  v                v                v
+----------+ +----------+ +-----------------+ +-------------+
| Det Head | | Map Head | | Occupancy Head  | |   Attributes|
| (Center) | | (Seg/Vec)| | (Voxel/NeRF)    | |(Traffic Lt)|
+----------+ +----------+ +-----------------+ +-------------+
     |             |               |                 |
  3D Boxes      Lane/Road      Free/Occ Grid     Red/Green
```

### 2.2 核心模块一：图像主干 (Backbone)

Backbone 负责从原始图像中提取“语义特征”。
*   **Orin 选型建议**：
    *   **Orin NX (16GB)**: 推荐使用 **ResNet-50** 或 **EfficientNet-B4**。甚至考虑 **RegNet**。
    *   **Orin AGX (32/64GB)**: 可以上 **Swin-Transformer (Tiny/Small)**，特征表达能力更强，但理延迟较高。
*   **输入分辨率**：
    *   不要直接喂 4K 原图！主流做法是 Resize + Crop。
    *   推荐尺寸：$512 \times 1408$ 或 $256 \times 704$。长宽比尽量保持 16:9 或更宽，以保留水平视野。
*   **特征金字塔 (FPN)**：
    *   输出多层特征（Stride 8/16/32）对于同时检测远处小车（主要靠 Stride 8）和近处大卡车（主要靠 Stride 32）至关重要。

### 2.3 核心模块二：视角转换 (View Transformation)

这是纯视觉感知的“圣杯”，将图像空间的特征 $(u, v)$ 映射到车辆周围的 BEV 空间 $(x, y, z)$。

#### 方案 A：LSS (Lift-Splat-Shoot) 类 —— 适合入门
*   **原理**：
    1.  **Lift**: 预测每个像素的深度分布 $D$（是一个概率向量，不是单值）。
    2.  **Splat**: 将特征根据深度“发射”到 3D 空间形成视锥点云。
    3.  **Shoot**: 通过 Sum-Pooling 将 3D 特征“拍扁”到 BEV 平面。
*   **优点**：逻辑清晰，易于可视化调试，对近距离物体效果好。
*   **缺点**：深度估计不准时，物体会“涂抹”在一条射线上；外参极度敏感。

#### 方案 B：Transformer (Query-based) 类 —— 进阶之选 (如 BEVFormer)
*   **原理**：
    1.  预定义 BEV 空间的 Grid（如 $200 \times 200$ 个格子），每个格子是一个 Learnable Query。
    2.  利用相机内外参，计算 Query 对应在图像上的投影点。
    3.  利用 **Deformable Attention** 只在投影点附近采样图像特征。
*   **优点**：稀疏采样计算量可控，不依赖显式深度预测，对相机安装误差有一定容忍度（通过 Attention 学习）。
*   **缺点**：训练收敛慢，显存占用大（需要存 7 路特征图）。

> **Rule of Thumb**：如果你是第一次 DIY，先用 **LSS** (如 BEVDet)，因为它的中间结果（深度图）可以直观检查。如果你的算力充足且追求 SOTA，上 **BEVFormer**。

### 2.4 核心模块三：时序融合 (Temporal Fusion)

**什么单帧不够？**
1.  **遮挡**：前一秒看到的车，这一秒被树挡住了，单帧会丢失目标。
2.  **测速**：单张图片无法区分静止的车和开动的车。

**实现机制**：
使用一个队列存储过去 $N$ 帧（例如过去 2 秒，每 0.5 秒一帧）的 BEV 特征。
*   **Ego-Motion Alignment（自车运动补偿）**：这是最关键的一步。
    *   读取 CAN 总线/IMU 的车速和角速度。
    *   计算当前帧 $t$ 相对于上一帧 $t-1$ 的位移 $(\Delta x, \Delta y)$ 和旋转 $\Delta \theta$。
    *   使用 `grid_sample` 将 $t-1$ 的 BEV 特征图平移旋转，使其与 $t$ 时刻的坐标系对齐。
    *   **Concatenate**：将对齐后的历史特征与当前特征在 Channel 维度拼接。

---

## 3. 任务头设计 (Task Heads)

### 3.1 3D 目标检测 (CenterPoint Head)
不推荐使用 Anchor-based（如 YOLO 风格）的方法，因为 3D Anchor 太难调。推荐 **Center-based**。

*   **Heatmap**: 预测物体中心点在 BEV 上的概率热力图。
*   **Regression**: 针对 Heatmap 上的峰值点，回归属性：
    *   Offset $(\delta x, \delta y)$: 修正网格量化误差。
    *   Z-axis: 地面高度 $z$ 和物体高度 $h$。
    *   Size: $w, l, h$。
    *   Rotation: $\sin(\theta), \cos(\theta)$。
    *   Velocity: $v_x, v_y$（纯视觉测速非常依赖时序融合）。

### 3.2 占用网络 (Occupancy Network)
这是解决**长尾问题（Long-tail problems）**的关键。

*   **定义**：不检测“这是什么”，只检测“这里是否被占据”。
*   **数据结构**：
    *   **BEV Segmentation**: 简化版。输出 $H \times W$ 的掩码，分为 0 (Free), 1 (Occupied), 2 (Unknown)。
    *   **3D Voxel Occupancy**: 完整版。输出 $H \times W \times Z$ 的体素网格。
*   **工程简化**：对于 Orin NX，跑全量 3D Occupancy 很吃力。建议采用 **"Height-compressed Occupancy"**，即输出 BEV 网格，但每个格子预测一个高度值（Ceiling height）或多层切片

### 3.3 交通灯与标志 (TSR/TLR)
**这是一个独立的小模型**，通常不直接在 BEV 网络里做。

*   **Pipeline**：
    1.  **Main Detector**: 在前视广角相机的全图上，用一个轻量级检测器（如 YOLOv8-Nano）找出所有可能的红绿灯/标志框（ROI）。
    2.  **Crop & Batch**: 将这些 ROI 抠出来，Resize 到 $96 \times 96$ 或 $128 \times 128$。
    3.  **Classifier**: 送入一个专门分类的小 CNN（如 ResNet-18），输出颜色（红/绿/黄）和语义（左转/直行/限速60）。
*   **原因**：BEV 网络经过多次下采样，红绿灯这种只有几个像素的物体特征早已丢失。必须回到原图 Crop。

---

## 4. 部署与 Orin 优化 (Deployment)

### 4.1 TensorRT 转换痛点
Python (PyTorch) 训练的模型不能直接上车。必须转 ONNX 再转 TensorRT Engine。

*   **Grid Sample**: PyTorch 的 `grid_sample` 在旧版 TensorRT 中支持不好，可能需要写 Plugin。
*   **BEV Pool / Scatter**: LSS 中的“把点云投射回网格”操作由 `cumsum` 实现，这是严重的串行瓶颈。
    *   **优化**：使用 NVIDIA 提供的 **BEVPoolv2** CUDA Kernel 替代。速度提升可达 10 倍。
*   **Deformable Attention**: 如果用 BEVFormer，这个算子必须用 TensorRT Plugin 实现（官方已有支持，但需编译）。

### 4.2 显存管理 (Memory)
*   **预分配 (Pre-allocation)**：在 C++ 推理代码中，所有 Buffer（输入图、中间特征、输出结果）必须在启动时 malloc 好。运行时严禁 `new/malloc`。
*   **FP16**: 必须开启。纯视觉模型对 INT8 量化比较敏感（尤其是深度估计部分），建议 Backbone 用 INT8，Head 用 FP16，View Transform 部分保持 FP16。

### 4.3 标定参数的注入
不要把相机内参写死在模型权重里！
*   **做法**：将 View Transformation 模块设计为接受两个输入：`Features` 和 `Calibration_Matrices`。
*   这样当车辆发生震动导致相机轻微移位，只需重标定并更新传入矩阵，无需重训模型。

---

## 5. 本章小结

1.  **核心公式**：$Feature_{BEV} = ViewTransform(Backbone(Images), Calibration)$。
2.  **LSS vs Transformer**：LSS 适合入门和近距，Transformer 适合高阶和远距。
3.  **时序是灵魂**：没有时序融合，就没有稳定的速度估计，也就无法进行安全的变道规划。
4.  **工程落地**：Occupancy 解决未知障碍物，专用分类器解决红绿灯，TensorRT 插件解决推理延迟。

---

## 6. 练习题

### 基础题

**Q1: 感受野与分辨率**
若输入图像为 $512 \times 1408$，Backbone 下采样 32 倍后，Feature Map 大小是多少？如果 BEV 空间覆盖 $100m \times 100m$，分辨率 $0.5m$，BEV Feature Map 大小是多少？
<details>
<summary>点击查看答案与提示</summary>

*   **提示**：除法运算。
*   **答案**：
    *   Image Feature Map: $16 \times 44$。
    *   BEV Grid: $200 \times 200$。
    *   注意：View Transformation 会将 $16 \times 44$ 的特征“撒到 $200 \times 200$ 的网格上。
</details>

**Q2: 坐标系变换链**
写出将一个图像像素 $(u, v)$ 转换到世界坐标系 $(x_w, y_w, z_w)$ 的矩阵相乘顺序。（假设已知深度 $d$）。
<details>
<summary>点击查看答案与提示</summary>

*   **答案**：
    $P_{world} = T_{ego \to world} \times T_{camera \to ego} \times \pi^{-1}(u, v, d)$
    其中 $\pi^{-1}$ 是内参逆矩阵。
    注意：这是计算机图形学的逆过程。
</details>

**Q3: 消失的红绿灯**
为什么在 BEV 网络中很难直接检测红绿灯？请从像素占比角度计算：假设红绿灯直径 0.3m，距离 100m，相机焦距 2000像素。它在图像上占几个像素？在 0.5m 分辨率的 BEV 网格上占几个格子？
<details>
<summary>点击查看答案与提示</summary>

*   **答案**：
    *   图像上大小 $\approx \frac{f \cdot H}{D} = \frac{2000 \times 0.3}{100} = 6$ 像素。6个像素在经过 Stride=32 的 Backbone 后，连 1 个特征点都占不到（$6/32 < 1$），信息完全丢失。
    *   BEV 上大小：0.3m < 0.5m，甚至填不满一个格子。
    *   结论：必须使用 ROI Crop + 独立小网络。
</details>

### 挑战题

**Q4: 深度估计的监督信号**
训练 LSS 类型的网络时，如果只有 7V 视频，没有 LiDAR 真值，如何监督“深度预测”模块？（这是 DIY 最常见的情况）。
<details>
<summary>点击查看答案与提示</summary>

*   **提示**：利用立体几何和时序一致性（Photometric Loss）。
*   **答案思路**：
    1.  **自监督（Self-Supervision）**：利用 $t$ 和 $t-1$ 帧。
    2.  假设深度网络预测了 $D_t$。
    3.  利用 $D_t$ 和相机的 Ego-Motion，将 $t$ 帧图像投影重构为 $t-1$ 帧的视角。
    4.  计算重构图像与真实 $t-1$ 帧图像的像素差（Photometric Error）。
    5.  最小化这个误差即可训练深度网络。这是 Tesla 等无 LiDAR 方案的核心训练逻辑。
</details>

**Q5: 滚转角 (Roll) 的致命影响**
车辆边压过减速带，发生 2° 的 Roll（侧倾）。如果感知模型没有补偿，会对 50m 处的车道线位置预测造成多大横向误差？（假设相机高 1.5m）。
<details>
<summary>点击查看答案与提示</summary>

*   **提示**：画图，近似计算 $\Delta y \approx D \times \tan(\Delta \theta)$。
*   **答案**：
    *   这不是简单的平移。侧倾会导致地平线倾斜。
    *   粗略估算：横向误差 $\approx 50m \times \tan(2^\circ) \approx 50 \times 0.035 = 1.75m$。
    *   **后果**：1.75m 足够让智驾系统认为车已经偏出车道，从而猛打方向盘“纠偏”，导致事故。
    *   **解决**：必须实时接入 IMU 数据，在 View Transformation 阶段动态调整外参矩阵的旋转部分。
</details>

---

## 7. 常见陷阱与错误 (Gotchas)

### 7.1 "鬼影" (Ghost Objects)
*   **现象**：车辆静止时检测正常，一旦起步，BEV 里的所有车都开始出现“双重影”或者位置滞后。
*   **原因**：**时间戳对齐错误**。相机的曝光时间戳、CAN 总线的车速时间戳、IMU 的时间戳没有在同一个时钟域，或者处理时序融合时弄反了 $T_{t-1 \to t}$ 的矩阵方向。
*   **调试技巧**：找一个静止的标志物，低速绕着它开。如果标志物在 BEV 里乱飘，说明外参或同步有问题。

### 7.2 远距离“发散”
*   **现象**：近处（0-30m）检测很准，超过 50m 距离检测框的深度误差呈指数级上升。
*   **原因**：这是单目/纯视觉的物理特性。像素平面上的 1 个像素误差，在远距离对应几米的深度误差。
*   **对策**：
    *   **安装长焦相机**：专门看远。
    *   **地平线假设约束**：强制网络学习物体接地点（Grounding point）。
    *   **不确定性输出**：让网络输出深度的方差 $\sigma^2$。规划模块对于远处 $\sigma$ 大的物体，应保留更大的安全余量。

### 7.3 ISP 导致的过拟合
*   **现象**：在训练集（白天晴天）表现完美，一到阴天或傍晚就瞎。
*   **原因**：训练数据 ISP 风格单一，模型记住了“亮度=距离”的错误相关性。或者使用了 Gamma 校正不一致的相机。
*   **对策**：
    *   **Data Augmentation**：训练时必须做 Color Jitter（色调、亮度、对比度随机扰动）。
    *   **BDA (BEV Data Augmentation)**：在 BEV 空间对点云/特征做随机缩放和旋转，强迫模型学习几何结构而非纹理。

### 7.4 内存泄漏 (Memory Leak)
*   **现象**：程序跑了 10 分钟后 Crash，报错 OOM (Out of Memory)。
*   **原因**：Python 的 List 不断 append 历史帧用于调试但没清理；或者 PyTorch 的 Computation Graph 在某些变量上没 detach，导致显存里存了几万张图的梯度。
*   **对策**：推理阶段加上 `with torch.no_grad():`，并手动 `del` 不用的中间变量，及时调用 `torch.cuda.empty_cache()`（慎用，会降速，最好是复用 Buffer）。
