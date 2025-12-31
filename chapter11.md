# Chapter 11：Vision + Language → Action (VLA) 模型上车

## 1. 开篇段落

在第 9 章和第 10 章中，我们构建了标准的**“感知-预测-规划-控制”模块化流水线**。这种架构稳健且可解释，但存在**信息瓶颈**：感知模块把丰富的世界压缩成几个 3D 框，丢弃了大量“难以描述”的语义信息（如路人的眼神、前车的异常姿态、积水路面的反光）。

本章我们将探索**具身智能（Embodied AI）**的前沿：**VLA（Vision-Language-Action）模型**。

VLA 试图模仿人类的思维方式——直接将视觉（Vision）与常识（Language）映射到驾驶动作（Action）。在 DIY 自动驾驶中，VLA 的最大价值不在于替代所有代码，而在于解决**长尾场景（Corner Cases）**和实现**自然语言交互**。

**本章将包含大量的工程细节**：不仅是模型原理，更包括如何把“视频+CAN信号”清洗成训练数据，以及如何在资源受限的 NVIDIA Orin 平台上压榨出每一滴算力。

**学习目标**：
*   **架构设计**：如何将 Vision Transformer (ViT) 与 LLM 缝合，并设计动作输出头（Action Head）。
*   **数据工程**：掌握从 ROS bag 到 `(Image, Text, Action)` 三元组的自动化构建流水线。
*   **动作空间**：深入理解离散化 Token 策略与自车坐标系转换。
*   **端侧部署**：学习 Orin 上的 4-bit 量化（AWQ/GPTQ）、KV Cache 优化与 TensorRT-LLM 部署。
*   **安全体系**：构建“规则兜底”护栏，防止大模型“幻觉”导致物理事故。

---

## 2. 核心论述：从 VLM 到 VLA

### 2.1 为什么要给车装上 LLM？

传统自动驾驶系统的痛点在于**泛化性**。
*   **规则系统**：`if 障碍物 == 锥桶 then 绕行`。
*   **VLA 系统**：`看到路上有个倒下的充气人偶 -> 知识库检索：这东西是软的，但也可能是人 -> 决策：减速并在保安全的前提下稍微借道绕行`。

VLA 本质上是一个**多模态大模型**，它输入图像和 Prompt，输出文本推理（Reasoning）和驾驶轨迹（Trajectory）。

### 2.2 系统架构：混合专家模式

为了在 DIY 硬件（单颗 Orin）上落地，我们不推荐纯 End-to-End 黑盒，而是推荐**VLA + 传统控制**的混合架构。

```ascii
[ 输入流 ]                                       [ VLA 模型内部 (黑盒) ]
                                              +----------------------------+
(1) 图像流 (7V) --> [特征提取] --> [ViT Encoder] --> [Projector] --+       |
    * 通常只用 Front / Front-Wide             (如 SigLIP/CLIP)     |       |
                                                                   v       |
(2) 文本指令 --> [Tokenizer] ------------------------------> [ LLM Backbone ]
    "前方路口右转"                                          (Llama3/Qwen2) |
                                                                   |       |
(3) 历史状态 --> [Tokenizer] --------------------------------------+       |
    "当前速度 30km/h"                                              |       |
                                              +--------------------+-------+
                                              |                    |
[ 输出流 ]                                 [文本头]             [动作头]
                                              |                    |
                                     "我看前面有施工..."    <ACT_X_12><ACT_Y_45>...
                                     (用于调试/解释)        (归一化的轨迹点)
                                                                   |
[ 执行流 ]                                                         v
                                                           [ 解析器 (Parser) ]
                                                                   | 
                                                         +---------+---------+
                                                         | 轨迹安全性校验 (Filter)|
                                                         +---------+---------+
                                                                   |
                                                         [ MPC 轨迹跟踪控制器 ]
                                                                   |
                                                           [ 线控底盘 DBW ]
```

### 2.3 关键组件深度解析

#### 2.3.1 视觉编码器 (Vision Encoder)
LLM 看不懂像素，必须先压缩成 Embedding。
*   **推荐选型**：SigLIP 或 CLIP-ViT-L/14。
*   **DIY 权衡**：Orin 显存有限，不要试图把 7 路相机的图都塞进去。**Rule of Thumb**：通常只输入**前视主相机**（处理红绿灯、车道）和**前视广角**（处理近处切入）。侧后方盲区检测建议仍由传统 CNN 负责，作为 VLA 的安全过滤器。

#### 2.3.2 投影层 (Projector)
连接视觉特征和 LLM 文本空间的桥梁。
*   **MLP**：简单，计算量小（LLaVA 方案）。
*   **Q-Former / Resampler**：能将不定长的视觉特征压缩成固定数量（如 64 个）Token，不仅节省显存，还能提高 LLM 推理速度（推荐）。

#### 2.3.3 动作空间 (Action Space) —— 核心难点

VLA 到底输出什么？这是成败的关键。

*   **方案 A：直接输出控制量（油门/方向盘）**
    *   *缺点*：不仅与车型强耦合（换辆车就要重训），而且非常危险。LLM 的输出带有随机性，直接控底盘容易画龙。
*   **方案 B：输出自然语言描述**
    *   *缺点*：“向左一点”太模糊，无法精确控制。
*   **方案 C：离散化轨迹 Token (Discretized Trajectory Tokens) —— <span style="color:green">推荐</span>**
    *   **原理**：将未来 3 秒的轨迹点 $(x, y)$ 归一化到 `[0, 1000]` 的整数区间。
    *   **词表扩展**：在 LLM 词表中新增 `<BIN_0>` 到 `<BIN_1000>` 等专用 Token。
    *   **输出格式**：模型输出 `<BIN_X_120> <BIN_Y_300> <BIN_X_130> <BIN_Y_310> ...` 代表一系列路点。
    *   **优势**：Transformer 擅长预测下一个 Token（分类任务），而不擅长回归浮点数。通过 Binning（分桶），我们将回归问题转化为了分类问题，大大提高了收敛速度。

---

## 3. 数据工程：构建 VLA 的“燃料”

没有数据，VLA 就是空壳。你需要构建一个自动化流水线（Data Pipeline），将你的驾驶日志转化为训练对。

### 3.1 原始数据需求
*   **视频**：前视相机，推荐降采样到 10fps 甚至 2-3fps（VLA 不需要高频）。
*   **里程计/IMU**：车辆的世界坐标位置 $(x, y, \theta)$。
*   **CAN 总线**：车速、方向盘转角、转向灯状态。

### 3.2 自动化标注流水线 (Auto-Labeling Pipeline)

人工手写“我为什么这么开”是不可能的。我们需要利用“大模型教小模型”。

1.  **轨迹提取 (Action Generation)**：
    *   根据时间戳，切取未来 3-5 秒的车辆位置。
    *   **坐标转换（重中之重）**：将世界坐标点转换到**当前时刻的自车坐标系（Ego Frame）**。
    *   *为什么？* 模型需要学习“相对我当前位置往哪走”，而不是学习经纬度。

2.  **推理生成 (Reasoning Generation)**：
    *   使用 GPT-4o 或云端 LLaVA-34B 等强力模型作为教师。
    *   **Input**：关键帧图像 + 车辆发生的动作（文本描述，如“车辆减速并向左变道”）。
    *   **Prompt**：“你是一个驾驶教练。看到这张图，而且已知司机采取了‘减速左转’的操作，请解释司机为什么要这么做？是因为红绿灯、障碍物还是导航？”
    *   **Output**：生成高质量的推理文本（Reasoning）。

3.  **数据清洗**：
    *   过滤掉静止不动的片段（除非是等红灯）。
    *   平衡数据：直行数据通常占 90%，需要大幅降采样，保留变道、转弯、交互等高价值数据

### 3.3 训练策略
*   **Pre-training**：通常基于现有的 VLM（如 LLaVA）起步，不需要从头预训练。
*   **Instruction Tuning (SFT)**：使用上述构建的 `(Image, Prompt) -> (Reasoning, Trajectory Tokens)` 数据进行微调。
*   **LoRA (Low-Rank Adaptation)**：在 DIY 场景下，全量微调 7B 模型需要 4-8 张 A100。使用 LoRA 可以在单张 RTX 4090 上完成训练，效果损失很小。

---

## 4. 端侧部署：Orin 上的极限挑战

Orin AGX (64GB) 的显存是统一的，系统、感知、规划都要抢。跑一个 7B 模型如果不优化，会直接 OOM（Out of Memory）。

### 4.1 模型量化 (Quantization)
*   **FP16**：7B 模型约占 14GB 显存。
*   **INT8**：约占 7-8GB。
*   **INT4 (AWQ/GPTQ)**：约占 4-5GB。<span style="color:red">**这是上车的唯一出路。**</span>
*   **推荐工具**：`AutoGPTQ` 或 `TensorRT-LLM` 的量化工具链。AWQ 在保持精度方面表现优异，特别适合对精度敏感的驾驶任务。

### 4.2 推理引擎优化
不要直接用 HuggingFace 的 `model.generate()`，太慢。
*   **TensorRT-LLM**：NVIDIA 官方方案，针对 Orin 架构深度优化，支持 In-flight batching 和 PagedAttention。能将推理速度提升 2-4 倍。
*   **vLLM**：社区方案，吞吐量大，但在单 batch（单车）延迟上不如 TensorRT-LLM 极致。
*   **KV Cache 显存管理**：Transformer 推理需要缓存 Key/Value 矩阵。随着对话/轨迹生成变长，显存占用会线性增加。需要在 TensorRT-LLM 中限制最大 Sequence Length（如 512 或 1024），避免显存爆炸。

### 4.3 异步流水线设计
VLA 很慢（5-10Hz），控制必须快（100Hz）。

```ascii
Timeline:
T=0ms   [Cam] -> [VLA Inference Start]
T=10ms  [AEB Check] -> [Control] (基于上一帧 VLA 轨迹)
T=20ms  [AEB Check] -> [Control]
...
T=150ms [VLA Inference Done] -> 更新轨迹缓存 (Trajectory Buffer)
```
*   **策略**：VLA 像是一个“战略家”，每 200ms 发送一次未来 3 秒的计划。MPC 控制器像是一个“执行官”，高频读取这个计划并执行。如果 VLA 卡住超过 500ms 没有新指令，MPC 应执行**MRM（最小风险机动，如缓刹停车）**。

---

## 5. 安全护栏 (Safety Guardrails)

这是区分“玩具”和“车”的关键。**永远假设 LLM 在胡说八道。**

### 5.1 护栏层级
1.  **Layer 1: 格式校验**
    *   检查输出是否包含合法的 `<BIN_...>` Token。
    *   检查生成的轨迹点数量是否完整（如必须是 5 个点）。
2.  **Layer 2: 运动学校验**
    *   计算轨迹的曲率：是否需要 200km/h 过弯？
    *   计算加速度：是否超过 +/- 0.5g？
    *   如果违规，丢弃指令，执行“车道保持”或“减速”。
3.  **Layer 3: 几何/地图校验 (Map Constraints)**
    *   将 VLA 轨迹投影到 HD Map（如果可用）或占用栅格（Occupancy Grid）上。
    *   **核心逻辑**：`if 轨迹点 in 障碍物区域 or 轨迹点 in 路沿外: REJECT`。
4.  **Layer 4: 独立 AEB (Last Resort)**
    *   无论 VLA 说什么，毫米波雷达检测到 TTC (Time to Collision) < 1.5s，直接物理刹车。

---

## 6. 本章小结

*   **VLA 是未来，也是猛兽**：它赋予了车辆常识，但带来了不可预测性。
*   **Token 是通用语言**：将图像、文本、动作全部 Token 化，统一在一个 Transformer 中预测。
*   **数据决定上限**：训练数据的质量（尤其是推理文本的逻辑性）比模型参数量更重要。
*   **Orin 部署必须量化**：4-bit 量化 + TensorRT-LLM 是标准配置。
*   **Trust but Verify**：VLA 负责提出建议，规则代码负责批准建议。

---

## 7. 练习题

### 基础题

**Q1. VLA 坐标系理解**
VLA 模型输出的轨迹点是 $(x, y)$。如果直接使用 GPS 的经纬度训练，会发生什么问题？为什么必须使用 Ego-centric（自车中心）坐标系？

<details>
<summary><strong>Hint</strong></summary>
思考一下，在不同的路口左转，经纬度变化规律一样？自车坐标系下的变化规律一样吗？
</details>

<details>
<summary><strong>参考答案</strong></summary>
**问题**：如果在经纬度下训练，同样的“左转”动作，在地球不同位置的数值完全不同，模型难以学到动作的本质规律（平移不变性），导致无法收敛或泛化能力极差。
**原因**：自车坐标系下，“左转”总是意味着 $y$ 坐标（横向）向左增加，$x$ 坐标（纵向）增加。这种模式在任何路口都是一致的，极大地降低了模型学习的难度。
</details>

**Q2. Prompt 工程**
设计一个 Prompt，用于输入给 VLM 教师模型（如 GPT-4V），让它根据图片和 CAN 信号生成解释。已知 CAN 信号显示：`speed: 0, brake: active`。

<details>
<summary><strong>Hint</strong></summary>
需要包含上下文、当前状态、以及要求输出的格式。
</details>

<details>
<summary><strong>参考答案</strong></summary>
```text
Role: Autonomous Driving Instructor.
Input Image: [View of a crosswalk with a pedestrian]
Telemetry: The car is currently stopped (Speed=0) with brakes engaged.
Task: Explain WHY the car is behaving this way based on the visual evidence in the image.
Output Format:
Reasoning: <Short explanation>
Target Action: <Stop/Go/Yield>
```
*(预期输出: Reasoning: I see a pedestrian crossing the street from left to right. The car is stopped to yield to the pedestrian.)*
</details>

**Q3. 量化计算**
一个 7B 参数的模型（Llama-2-7B），参数存储为 FP16（2 bytes）。
(1) 模型权重占用多少显存？
(2) 如果使用 INT4（0.5 bytes）量化，权重占用多少显存？
(3) Orin Nano (8GB 内存) 能跑得动吗？（考虑系统开销）

<details>
<summary><strong>Hint</strong></summary>
1B = $10^9$。除了权重，推理时还需要 KV Cache 和激活值显存。
</details>

<details>
<summary><strong>参考答案</strong></summary>
(1) FP16: $7 \times 10^9 \times 2 \text{ Bytes} \approx 14 \text{ GB}$。
(2) INT4: $7 \times 10^9 \times 0.5 \text{ Bytes} \approx 3.5 \text{ GB}$。
(3) **勉强/困难**。虽然权重仅占 3.5GB，但加上 Ubuntu 系统 (~1.5GB)、CUDA 上下文 (~0.5GB)、输入图像的视觉编码器 (~0.5GB) 和推理时的 KV Cache (~1-2GB)，8GB 内存会非常吃紧，极其容易 OOM 或频繁 Swap 导致卡顿。建议至少 16GB 内存（Orin NX/AGX）。
</details>

### 挑战题

**Q4. 编程题：世界坐标到自车坐标转换**
编写一个 Python 函数 `transform_to_ego(car_pose, future_points)`。
*   `car_pose`: `(x, y, yaw)`，当前车辆在世界坐标系的位置和航向角（弧度）。
*   `future_points`: list of `(x, y)`，未来轨迹点（世界坐标）。
*   返回：转换后的局部坐标点列表。

<details>
<summary><strong>Hint</strong></summary>
你需要用到旋转矩阵的逆变换。先平移（减去车位置），再旋转（减去车航向）。
$$ x_{local} = (x_{world} - x_{car}) \cos(\theta) + (y_{world} - y_{car}) \sin(\theta) $$
注意：这取决于你的坐标系义（x向前还是y向前）。假设 x向前，y向左。
</details>

<details>
<summary><strong>参考答案</strong></summary>

```python
import numpy as np

def transform_to_ego(car_pose, future_points):
    """
    Transforms points from World Frame to Ego Frame.
    Standard: X-forward, Y-left.
    """
    cx, cy, cyaw = car_pose
    ego_points = []
    
    # 旋转矩阵 (逆向旋转，即旋转 -cyaw)
    # R = [ cos  sin]
    #     [-sin  cos]
    cos_a = np.cos(cyaw)
    sin_a = np.sin(cyaw)
    
    for px, py in future_points:
        # 1. 平移
        dx = px - cx
        dy = py - cy
        
        # 2. 旋转 (投影到车身轴)
        # x_ego 是 dx 在车头方向的投影
        # y_ego 是 dy 在车身左侧方向的投影
        x_ego = dx * cos_a + dy * sin_a
        y_ego = -dx * sin_a + dy * cos_a
        
        ego_points.append((x_ego, y_ego))
        
    return ego_points
```
</details>

**Q5. 思考题：因果混淆 (Causal Confusion)**
在训练 VLA 时，如果入的图像中包含了**仪表盘**（能看到刹车灯亮起或速度表读数），会发生什么严重后果？模型会学到什么“作弊”手段？

<details>
<summary><strong>Hint</strong></summary>
模型是懒惰的，它会寻找通过 loss 最短的路径。
</details>

<details>
<summary><strong>参考答案</strong></summary>
**后果**：模型会产生**因果混淆**。
**解释**：模型会发现：“只要图像里那个红灯（刹车指示灯）亮了，输出动作就是‘刹车’”。它不再观察路面的行人或红绿灯，而是通过“偷看”自己的状态来预测动作。
**实际上车时**：这是灾难性的。因为上车时，刹车灯是**结果**，不是**原因**。模型会等待刹车灯亮才输出刹车指令，但刹车灯不亮它就不输出，导致车辆永远不会主动刹车，形成死锁。
**解决**：Crop（裁剪）图像，严禁将车辆内部仪表盘、方向盘等状态信息放入视觉输入中。
</details>

---

## 8. 常陷阱与错误 (Gotchas)

### 8.1 "Tokenizer" 的数字陷阱
*   **陷阱**：使用默认的 Llama Tokenizer 处理坐标数字 "128"。
*   **现象**：Tokenizer 可能会把它拆成 "1", "2", "8" 或者 "12", "8"。对于模型来说，"128" 和 "129" 在 Embedding 空间中可能毫无关系，甚至距离很远。
*   **解决**：务必使用 **Special Tokens** 策略（如 `<BIN_128>`）或修改 Tokenizer 确保数字不被拆分，或者直接回归归一化的浮点数（虽然较难收敛）。在 DIY 中，推荐扩展词表法。

### 8.2 多相机融合的带宽灾难
*   **陷阱**：试图把 6 路环视 + 1 路前视全部喂给 VLA。
*   **现象**：Prompt 长度爆炸（每张图 256 tokens * 7 = 1792 tokens），Orin 的显存瞬间被 KV Cache 吃光，推理延迟飙升到 1秒/帧。
*   **Rule of Thumb**：VLA 核心只看**前视（Front）**。侧后方的情况应该由轻量级检测网络处理，并以文本形式（如 Prompt: "Left lane is occupied"）或在后处理段注入。不要让 LLM 充当环视感知器。

### 8.3 坐标系定义不一致
*   **陷阱**：数据处理用的是 "X-Right, Y-Down"（图像坐标系），控制接口用的是 "X-Forward, Y-Left"（车辆坐标系）。
*   **现象**：车在直行时正常，一旦要转弯，就会反向猛打方向盘，或者在该加速时减速。
*   **调试**：在实车测试前，必须进行**可视化回放（Visual Replay）**。将模型生成的轨迹点画在原始视频上，肉眼检查其逻辑是否符合人类直觉。

### 8.4 忽略了 System Prompt
*   **陷阱**：直接问模型 "What to do?"。
*   **现象**：模型开始写诗、讲笑话或者输出通用的安全建议（“请注意安全驾驶”），而不是输出轨迹。
*   **解决**：System Prompt 必须强力约束角色和输出格式。例如："You are a strict trajectory planner. Output ONLY JSON."。
