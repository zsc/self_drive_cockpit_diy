# Chapter 13：导航软件接入（路线规划/车道级引导/语音播报）

## 1. 开篇段落

在自动驾驶的分层架构中，感知解决“周围有什么”，定位解决“我在哪”，控制解决“怎么开”，而导航（Navigation）解决的是最根本的哲学问题：**“我要去哪里”**。

对于人类司机，导航只是一个提供建议的辅助屏幕；但对于 DIY 的 7V 自动驾驶汽车，导航软件必须被“降级”为一个传感器，或者“升级”为一个**任务规划器（Mission Planner）**。它负责生成全局拓扑路径（Global Route），并将人类模糊的意图（“公司”）转化为机器可执行的数学约束（“沿 G2 京沪高速行驶 15km，在 K1024 处向右变道进入匝道”）。

本章的学习目标不是教你如何开发一个高德地图 APP，而是掌握**如何打通 Android 座舱域（IV）与 Orin 智驾域（AD）之间的任督二脉**。我们将深入探讨如何解构商业地图 SDK，提取车道级引导数据，设计跨域通信协议，处理令无数工程师头秃的坐标系问题，并最终实现视听一体的智能引导。

---

## 2. 文字论述

### 13.1 系统架构：从座舱到智驾的数据流

在 7V 架构中，导航软件通常运行在座舱域（通常是 Android 或 Linux），而智驾算法运行在 Orin（Ubuntu/Jetson Linux）。这构成了典型的**跨域（Cross-Domain）通信**场景。

#### 逻辑架构图

```ascii
[ Human / VLA ] --(Voice/Touch)--> [ Navigation APP / SDK (Android) ]
                                          |
                                          | (1. Route Calculation)
                                          v
                                 [ Nav Bridge Service (Android Native) ]
                                          | - Extracts Guidelines
                                          | - WGS84 <-> GCJ02 Conversion
                                          | - Protobuf Serialization
                                          |
============== Ethernet / SOME/IP / DDS (The Domain Boundary) =================
                                          |
                                          v
                                  [ Global Route Receiver (Orin) ]
                                          |
                                          +-----> [ Planning Module ]
                                          |         (Mission Planner)
                                          |         - Needs: Topology, Lane Constraints
                                          |         - Output: Behavior State (Lane Change)
                                          |
                                          +-----> [ Localization Module ]
                                                    (Map Matching)
                                                    - Needs: Road geometry for validation
```

**核心模块职责：**
1.  **Nav Bridge Service**：这是一个我们在 Android 端开发的后台服务（Service），它通过 JNI 或 SDK 回调（Callback）“监听”前台导航 APP 的状态，将 Java 对象“偷”出来，转化为 C++ 结构体。
2.  **Domain Boundary**：物理介质通常是车载以太网。协议层建议使用 **DDS (Data Distribution Service)** 或 **SOME/IP**，对于 DIY 甚至可以用 TCP/ZMQ，但必须保证低延迟。

### 13.2 数据协议设计：智驾需要什么？

不要只发一张截图或一句话给 Orin。Orin 需要结构化的数据。你需要定义一个 IDL（Interface Definition Language），例如 Protobuf 或 ROS2 `.msg`。

**关键数据结构定义（Reference）：**

1.  **导航状态 (NavStatus)**:
    *   `state`: IDLE / NAVIGATING / ARRIVED / REROUTING
    *   `destination`: (Lat, Lon)
    *   `remaining_distance`: meters
    *   `remaining_time`: seconds

2.  **机动动作 (Maneuver / GuideStep)**:
    *   这是最重要的指令。告诉 Planner 前方路口怎么走。
    *   `action_type`: STRAIGHT, TURN_LEFT, TURN_RIGHT, U_TURN, MERGE_LEFT, EXIT_RIGHT...
    *   `distance_to_action`: meters (距离下一个动作点的距离，动态倒数)
    *   `next_road_name`: string

3.  **车道信息 (LaneInfo)** - **L2+ 核心**:
    *   我们需要知道当前道路有几条车道，以及我们**应该**在哪条车道。
    *   结构：`List<LaneAttribute>`
    *   `LaneAttribute`:
        *   `lane_index`: 0 (Leftmost) to N
        *   `status`: RECOMMENDED (推荐), AVAILABLE (可用), BLOCKED (不可用/公交/逆向)

**Rule of Thumb（经验法则）：**
*   **频率**：导航数据不需要像 IMU 那样 100Hz。**1Hz - 5Hz** 通常足够。
*   **冗余**：每次发送包时，尽量含“当前动作”和“下一个动作”（Next & NextNext），防止丢包导致智驾在路口“瞎了”。

### 13.3 坐标系的诅咒：WGS84, GCJ02 与 BD09

这是所有中国开发者必经的磨难。

*   **WGS84**：国际标准。你的 GPS 接收机、IMU、Orin 的定位输出、开源 OSM 地图、ROS 默认坐标系。
*   **GCJ02 (火星坐标)**：国家测绘局标准，加入非线性偏移。高德、腾讯、国内 Google 地图使用。
*   **BD09**：百度坐标。在 GCJ02 基础上再次加密。

**工程陷阱**：
你不能简单地用“加减常量”来转换，因为偏移量是随经纬度变化的。

**正确的数据流转策略（The Gateway Pattern）：**

1.  **入站（Orin -> Android）**：
    *   Orin 发送车辆定位 `(Lat_84, Lon_84)` 给 Android。
    *   Android 的 Nav Bridge 收到后，调用 `Transform_WGS84_To_GCJ02()`。
    *   将转换后的坐标传给高德/百度 SDK 用于显示光标。
    *   *注意：如果使用了 Android 系统的 `LocationManager`，系统底层可能已经魔改过一次了，务必实测验证。*

2.  **出站（Android -> Orin）**：
    *   导航 SDK 规划出一条路径，由一串点组成 `[(Lat_gcj, Lon_gcj), ...]`。
    *   Nav Bridge 遍历这些点，调用 `Transform_GCJ02_To_WGS84()`（这是一个迭代逼近算法，因为加密不可逆，只能反向逼近）。
    *   将转换后的 WGS84 路径点序列化发送给 Orin。

### 13.4 车道级引导与变道时机 (Lane-Level Guidance)

导航 SDK 通常会返回类似这样的 Bitmap 或数组：`[0, 0, 1, 1, 0]`（共5车道，推荐中间两条）。

**规划策略（Planning Strategy）：**

1.  **决策窗口（Decision Window）**：
    *   不要等到导航说“请向右变道”才动作。
    *   Orin 的 Behavior Planner 应该实时计算 `Cost = f(Current_Lane, Recommended_Lane)`。
    *   当 `Current_Lane` 不在 `Recommended_Lane` 集合中时，产生一个**“全局变道请求（Global Lane Change Request）**。

2.  **执行逻辑**：
    *   全局规划器发出请求 -> 局部规划器（Local Planner）寻找空挡（Gap） -> 轨迹生成器（Trajectory Generator）执行变道。

3.  **倒计时陷阱**：
    *   如果距离路口仅剩 200米，且需要跨越 3 条车道。
    *   导航可能仍然显示“推荐最右侧”，但物理上已不可能完成。
    *   **安全守则**：智驾系统必须具备**“错过路口重算（Missed Turn Re-routing）”**的能力，绝不能为了强行听从导航而发生实线变道或危险加塞。

### 13.5 语音播报与音频焦点 (Audio Focus)

在 DIY 智能座舱中，你可能有多个发声源：
*   智驾告警（Beep/TTS）：运行在 Orin 或 MCU 上。
*   导航播报：运行在 Android 上。
*   音乐播放器：运行在 Android 上。

**混音架构（Audio Mixing）：**

*   **硬件混合（Hardware Mixing）**：最可靠。智驾域有一个独立的蜂鸣器或连接到功放的独立通道（Emergency Channel。无论 Android 死机与否，告警都能响。
*   **软件焦点（Android AudioFocus）**：
    *   导航 APP 应申请 `AUDIOFOCUS_GAIN_TRANSIENT_MAY_DUCK`。
    *   这意味着当导航说话时，音乐会自动降低音量（Ducking），说完恢复。
    *   **智驾告警**：如果走 Android 通道，应申请最高优先级，并暂停其他所有声音。

### 13.6 离线导航与降级

如果你的车开到了深山老林，没有 4G/5G 信号：
1.  **在线 SDK**：通常会无法规划，或只能浏览缓存地图。
2.  **开源兜底（OSRM/GraphHopper）**：
    *   在 Orin 上部署一个轻量级的 OSRM 服务，加载本地 OSM 地图包（.pbf）。
    *   当 Android 端在线导航失效时，自动切换到 Orin 本地拓扑规划。
    *   虽然没有实时路况，但能保证自动驾驶系统知道“沿着这条路走 50km 不偏离”。

---

## 3. 本章小结

*   **角色定位**：导航软件是智驾系统的**Mission Planner**，负责输出全局令。
*   **通信接口**：必须通过 DDS/Protobuf 等方式定义严格的数据结构，包含**机动类型（Maneuver）**和**车道约束（Lane Info）**。
*   **坐标转换**：在数据传输的边界（Gateway）统一处理 **GCJ02 <-> WGS84** 转换，严禁在系统内部混用。
*   **车道决策**：利用导航的车道建议（Recommended Lane）提前生成变道请求，但执行层面必须由局部规划器根据安全约束决定（Safety First）。
*   **音频管理**：实现 Ducking 机制，确保安全告警拥有物理层或系统层的最高优先级。

---

## 4. 练习题

### 基础题

**Q1. 坐标系转换精度验证**
编写一个 Python 脚本，实现 `wgs84_to_gcj02` 和 `gcj02_to_wgs84` 函数（网上有开源实现）。
输入坐标：`(116.397428, 39.90923)`（天安门附近 WGS84）。
先转为 GCJ02，再转回 WGS84。计算转换前后的欧氏距离误差。
*Hint: 使用 `geopy.distance` 或 Haversine 公式计算距离。误差应小于 0.5 米才算合格的“迭代反解”算法。*

<details>
<summary>点击展开答案</summary>
<strong>思路：</strong>
1. 找到开源的 `eviltransform` 或类似库。
2. 正向转换：WGS -> GCJ (直接公式)。
3. 反向转换：GCJ -> WGS (通常是个二分法或迭代逼近过程，因为公式不可逆)。
4. 如果只用简单的 `Lat - delta` 近似反解，误差可能高达几米。必须验证迭代法的精度。
</details>

**Q2. 协议设计**
设计一个 ROS2 消息文件 `NavigationCommand.msg`。
要求包含：当前时间戳、序列号、当前动作类型（枚举）、到动作点的距离、推荐车道列表（数组）。

<details>
<summary>点击展开答案</summary>
<strong>参考定义：</strong>
```text
# NavigationCommand.msg
std_msgs/Header header

uint8 ACTION_STRAIGHT=0
uint8 ACTION_LEFT=1
uint8 ACTION_RIGHT=2
uint8 ACTION_U_TURN=3
uint8 ACTION_MERGE_LEFT=4
uint8 ACTION_MERGE_RIGHT=5

uint8 action_type
float32 distance_to_action  # meters

# Bitmap for 8 lanes. 1=Recommended, 0=Avoid
# e.g. 00011000 means middle two lanes are good
uint8 recommended_lanes_bitmap 

string next_road_name
```
</details>

**Q3. 延迟计算**
如果车辆以 120km/h (33.3 m/s) 行驶。
导航 SDK 每 1秒 更新一次数据。数据传输延迟 200ms。
在最坏情况下，Orin 收到的“距离路口还有 X 米”的数据，实际上已经滞后了多少米？

<details>
<summary>点击展开答案</summary>
<strong>答案：</strong>
最坏情况 = 两次更新间隔 + 传输延迟。
即数据刚产生时没发，等了 0.99s 才发下一帧，加上传输 0.2s。
总滞后时间 ≈ 1.2s。
滞后距离 = 33.3 m/s * 1.2s ≈ 40 米。
<strong>启示：</strong> 40米的误差对于高速下匝道是致命的。因此，Orin 收到数据后，不能直接用里面的 `distance`，而应该记录收到时的 absolute coordinate (Lat/Lon) of the action point，然后结合 Orin 自己的高频定位实时计算 `current_dist = dist(ego_pose, action_point)`。不要信任导航发来的动态距离倒数。
</details>

### 挑战题

**Q4. 匝道分流算法（Split Logic）**
场景：前方 Y 型岔路口，左边去机场（主路），右边去市区（匝道）。导航要求“向右前方行驶”。
感知系统检测到车道线分叉，形成了左侧车道和右侧车道。
Orin 的规划器如何结合感知车道线 ID 和导航指令，选择正确的车道 ID？

<details>
<summary>点击展开答案</summary>
<strong>工程逻辑：</strong>
1. <strong>拓扑绑定：</strong> 感知模块输出 `Lane_L` 和 `Lane_R` 的几何信息。
2. <strong>地图匹配：</strong> 导航指令“Right Turn/Bear Right”。
3. <strong>Cost Function：</strong>
   - 构建一个代价函数 `J`。
   - `J(Lane_L)` = 几何平滑度 + 导航意图惩罚 (高)。因为导航说向右，去左边的 Cost 极高。
   - `J(Lane_R)` = 几何平滑度 + 导航意图惩罚 (零)。
4. <strong>选择：</strong> 选择 Cost 最小的 `Lane_R` 作为 Target Lane。
5. <strong>关键点：</strong> 如果此时右侧堵死，左侧空闲，智驾能否变道？不能。因为这是路由约束（Hard Constraint），不是效率优化。除非用户修改目的地。
</details>

**Q5. 导航与现实冲突的仲裁（Arbitration）**
导航地图显示前方道路限速 120km/h。
但是你的前视相机（TSR 模块）识别到了路边临时的施工限速牌 “60”。
请设计一套仲裁逻辑，决定最终控制速度，并解释如何处理误检（False Positive）。

<details>
<summary>点击展开答案</summary>
<strong>逻辑设计：</strong>
1. <strong>源头：</strong> Map_Limit = 120, Vision_Limit = 60.
2. <strong>融合策略：</strong> 
   - <strong>安全最低原则 (Min Policy)：</strong> `Final_Limit = min(Map_Limit, Vision_Limit)`。所以在这种情况下，取 60。
3. <strong>防误检（去抖动）：</strong>
   - 视觉识别通常有噪声（把广告牌看成限速）。
   - <strong>时序滤波：</strong> 只有连续 N 帧（或 1秒内 80% 的帧）都识别到 60，才采信 Vision_Limit。
   - <strong>地理围栏：</strong> 限速牌通常出现在路侧。如果识别框在天空或路中间，过滤掉。
   - <strong>众包校验（高级）：</strong> 真正的量产车会对比云端其他车辆的通过数据。DIY 车只能依赖保守策略：宁可误减速，不能超速。
</details>

**Q6. 高架桥上下层识别（Z-Axis Problem）**
在高架桥下行驶，GPS 信号漂移到了高架桥面上。导航错误地指示“前方无出口，请直行”（这是桥上的路况），但实际上你在桥下，前方红绿灯需要停车。
作为系统设计者，除了加装昂贵的高精定位模块，还有什么低成本软件方案可以辅助判断我在桥上还是桥下？

<details>
<summary>点击展开答案</summary>
<strong>方案：</strong>
1. <strong>气压计（Barometer）：</strong> 许多手机和开发板（如 Orin 扩展板）带有气压计。
   - 记录上桥前的气压基准。
   - 如果气压显下降（海拔上升 10-20米），大概率在桥上。
   - 如果气压不变，在桥下。
2. <strong>视觉特征（Visual Context）：</strong>
   - 训练一个简单的分类器：`Scene_Classifier(Image) -> {Open_Sky, Under_Bridge/Tunnel}`。
   - 桥下通常光线较暗，头顶有巨大的混凝土结构，无天空或天空受限。
   - 桥上视野开阔，有天空。
3. <strong>信号特征（SNR）：</strong>
   - 桥下 GPS 信号信噪比（SNR）极差，可见卫星数少，或者多径效应严重。
   - 桥上信号通常很好。
综合这三个特征进行贝叶斯推断。
</details>

---

## 5. 常见陷阱与错误 (Gotchas)

### 5.1 "吸附"（Map Matching）带来的幻觉
*   **现象**：车辆在辅路行驶，但导航界面为了好看，强行把图标吸附到了主路上。此时导航输出的 `current_road_name` 变成了“京沪高速”（主路）。
*   **后果**：智驾系统误以为在高速上，直接把 ACC 设定速度拉到 120km/h，而在辅路（限速 60）狂奔。
*   **调试**：在 Orin 端永远不要只信导航发来的“当前道路信息”。必须要结合**定位置信度（Localization Confidence）**。如果 GPS 协方差很大，或者横向误差（Cross-track error）在主辅路之间跳变，智驾应进入**降级模式（Degraded Mode）**，限制最高车速，仅依赖视觉感知行驶。

### 5.2 重新规划（Re-routing）时的状态震荡
*   **现象**：用户走错路，导航开始计算新路线。在计算的 1-2 秒内，导航数据包中的“下一动作”可能为空，或者残留着旧路线的数据。
*   **后果**：智驾系统在路口突然失去目标，或者先向左打方向（旧指令），0.5秒后又向右打方向（新指令），导致“蛇形画龙”。
*   **对策**：
    1. 导航 SDK 在重算时，必须发送 `NavStatus = REROUTING`。
    2. Orin 收到 `REROUTING` 后，**保持当前车道**（Lane Keep），禁止变道，并平缓减速，等待新路径生成。
    3. 增加**路径锁存（Path Latching）**机制，新路径必须稳定 3 帧以上才执行。

### 5.3 忽略了 Android 的 Doze 模式
*   **现象**：车跑着跑着，导航数据突然断流了，或者延迟变大到几秒。
*   **原因**：Android 系统为了省电，把后台的 Nav Bridge Service 杀了，或者限制了网络/CPU。
*   **对策**：
    *   Nav Bridge Service 必须是 **Foreground Service**（带一个通知栏图标）。
    *   申请 **Wakelock**。
    *   在 Android 设置中将应用加入“电池优化白名单”。
    *   **心跳检测**：Orin 如果 500ms 没收到导航包，立刻报警并请求接管。

### 5.4 目的地在“路网外”
*   **现象**：你要去野餐，目的地在地图上的一片绿地里（Off-road）。导航只能规划到最近的路边，然后显示“剩余 0米”。
*   **后果**：到达路边后，智驾认为任务完成，直接在马路中间停车（P挡）。
*   **对策**：
    *   定义“到达逻辑：当 `dist_to_dest < 50m` 时，提醒用户“即将到达，请接管寻找停车位”。
    *   除非在停车场地图内，否则智驾系统不应自动执行“停车入位”动作，应交还给驾驶员或切换到低速泊车模式（AVM）。
