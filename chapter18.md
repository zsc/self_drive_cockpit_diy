# Chapter 18: OTA 机制（A/B 分区、签名、灰度与回滚）

## 18.0 开篇与学习目标

**为什么 OTA 是 DIY 自动驾驶的生命线？**
在传统汽车中，软件更新可能意味着去 4S 店烧录一整天。但在 DIY 自动驾驶项目中，迭代速度是核心。你可能白天采集了新的 Corner Case 数据，晚上训练了新的 VLA（Vision-Language-Action）模型，第二天早上就希望它跑在车上。
然而，OTA（Over-the-Air）也是风险最高的环节。一次失败的内核更新可能导致车辆在高速公路上失去动力，或者让 Orin 变成无法启动的“砖头”。

**本章目标：**
*   **架构设计**：构建以 Android 座舱为交互主控、Orin 为计算核心、MCU 为执行末端的全链路 OTA 架构。
*   **系统级原子性**：详解 Linux (Orin) 与 Android 的 **A/B 分区（Dual Slot）** 机制。
*   **大模型特化**：解决 VLA 模型与高精地图动辄 10GB+ 的**差分更新**与**流式加载**问题。
*   **安全闭环**：实现从云端签名到车端验签、解密、防回滚的完整安全链。
*   **策略工程**：设计无人值守的**自动回滚（Rollback）**与**健康检查（Health Check）**脚本。

---

## 18.1 泛车载 OTA 总体架构

在我们的 7V 架构中，存在多个异构计算单元。我们不能简单地跑一个 `git pull`。我们需要一个分层的 OTA 编排系统。

### 18.1.1 角色分配
*   **OTA Master（指挥官） -> Android 座舱域控**
    *   **职责**：与云端通信、下载管理、UI 交互（弹窗提示、进度条）、用户授权、下发指令给子设备。
    *   **优势**：Android 拥有完善的 NetworkManager 和 UI 框架，且通常网络连接（4G/5G/Wi-Fi）挂载在此。
*   **OTA Slave（执行官） -> Orin 智驾域控**
    *   **责**：接收来自 Master 的数据包，执行 OS/Docker/模型更新，汇报安装进度与结果。
*   **OTA Leaf（末端节点） -> 线控网关 (MCU/STM32)**
    *   **职责**：被动接收固件刷写（通常由 Orin 通过 CAN/串口 进行 UDS 刷写）。

### 18.1.2 网络拓扑与数据流
```ascii
[ 云端 Cloud / S3 Bucket ]
        |
        | (HTTPS / MQTT)
        v
+-----------------------------+
| [ Android 座舱 (Master) ]   |
| 1. 查询版本 (Version Check) |
| 2. 下载差分包 (Download)    | <--- 存放于 NVMe 缓存区
| 3. 校验签名 (Verify)        |
+-------------+---------------+
              | (车载以太网 / TCP / SOA)
              v
+-----------------------------+       +-------------------+
| [ Orin 智驾域 (Slave) ]     | ----> | [ 线控 MCU ]      |
| 1. 接收数据流               | (CAN) | (UDS Bootloader)  |
| 2. 写入 Slot B (Inactive)   |       +-------------------+
| 3. 切换 Boot 标志           |
+-----------------------------+
```

---

## 18.2 核心机制：A/B 分区 (Dual Slot System)

A/B 分区是车规级 OTA 的黄金标准，它保证了**原子性（Atomicity）**——更新要么完全成功，要么完全失败，不存在“更新了一半”的中间态。

### 18.2.1 磁盘布局 (Partition Layout)
在 Jetson Orin 的 NVMe SSD 上，我们需要规划如下分区结构：

| 分区名 | 描述 | 大小示例 | 属性 |
| :--- | :--- | :--- | :--- |
| `Partition Table` | GPT 表 | - | - |
| `Bootloader A` | UEFI/CBoot (Active) | 64MB | 只读 |
| `Bootloader B` | UEFI/CBoot (Backup) | 64MB | 可写 |
| `Rootfs A` | **当前系统** (Slot 0) | 50GB | 挂载为 / (RO) |
| `Rootfs B` | **备用系统** (Slot 1) | 50GB | 闲置 (用于写入) |
| `Data` | 用户数据 | 剩余空间 | 挂载为 /data, /home |
| `OTA_Cache` | 下载缓冲 | 20GB | 临时存储更新包 |

> **关键点**：`Rootfs` 建议设置为**只读 (Read-Only)**。所有应用产生的日志、配置、模型缓存都必须指向 `Data` 分区。这样以确保每次重启系统状态都是确定的（Stateless OS）。

### 18.2.2 状态机流转 (State Machine)
这是 OTA 客户端（如 RAUC 或 Android UpdateEngine）的核心逻辑：

1.  **Idle**: 运行在 Slot A。
2.  **Installing**: 正在向 Slot B 写入数据（后台进行，不影响驾驶）。
3.  **Active**: 写入完成，将 Bootloader 的 `active_slot` 标记设为 B。
4.  **Rebooting**: 系统重启。
5.  **Tentative (试探运行)**: Bootloader 加载 Slot B。此时系统处于“未确认”状态。如果此时发生看门狗超时（Crash），硬件会自动切回 Slot A。
6.  **Health Check**: 操作系统启动，运行自检脚本（检查相机、模型加载）。
7.  **Confirmed (Good)**: 自检通过，脚本调用 `mark_boot_successful()`。Slot B 正式成为稳定版本。

---

## 18.3 软件与模型的分层更新策略

不同的数据类型需要不同的更新策略，不能一刀切。

### 18.3.1 Level 1: 操作系统 (OS Image) —— 块级差分
*   **对象**：Ubuntu 内核、驱动 (L4T)、CUDA 库。
*   **痛点**：体积大，微小改动会导致整个文件 Hash 变化。
*   **方案**：**块级差分 (Block-based OTA)**。
    *   不对比文件，而是对比磁盘块。
    *   工具：`desync`, `casync` 或 Android 的 `payload_generator`。
    *   **优势**：即使只修改了 1KB 的配置，差分包也只有几 KB，而不是几 GB。

### 18.3.2 Level 2: 应用容器 (Docker) —— 层级复用
*   **对象**：感知节点、规划控制节点、Webserver。
*   **方案**：利用 Docker Registry 的 Layer 机制。
    *   基础镜像 `dustynv/ros:humble-pytorch-l4t-r35.3.1` (5GB) 通常不变。
    *   你的业务代码 `my-planning:v2.1` 只是顶层的一个 Layer (50MB)。
    *   OTA 时仅 `docker pull` 变动的 Layer。

### 18.3.3 Level 3: VLA 模型与地图 —— 内容寻址与切片
*   **对象**：7B 参数的 VLA 模型 (14GB)、高精地图。
*   **痛点**：二进制结构复杂，传统差分效率；A/B 分区存不下两份模型。
*   **方案**：**文件级原子替换**。
    *   **模型**：将模型权重文件放在 `Data` 分区。更新时，下载 `model_v2.pt.tmp`，校验通过后，执行 `mv model_v2.pt.tmp model_v2.pt`，并更新符号链接 `current_model -> model_v2.pt`。
    *   **LoRA 适配器**：对于大模型，尽量冻结 Backbone，只更新 Adapter 权重（仅几十 MB）。
    *   **地图**：按 Tile（网格）切割。通过 `Sqlite` 或文件树存储。仅更新哈希值变动的 Tile。

---

## 18.4 安全体系：构建信任链

若 OTA 接口被黑客攻破，你的车就是别人的遥控玩具。

### 18.4.1 签名与验签流程
不要仅依赖 HTTPS。数据包本身必须签名。

1.  **构建服务器 (Build Server)**:
    *   生成更新包 `update.zip`。
    *   计算 SHA256 Hash。
    *   使用 **私钥 (Private Key)** 对 Hash 加密 -> 生成 `signature.sig`。
    *   私钥必须**离线存储**（Air-gapped）或存放于 HSM 中

2.  **车端 (Car)**:
    *   Orin 的 Fuse 中烧录了 **公钥 Hash**，或者公钥存放在只读文件系统中。
    *   下载 `update.zip` 和 `signature.sig`。
    *   使用公钥解密 `signature.sig` -> 得到 `Hash_A`。
    *   计算 `update.zip` 的 `Hash_B`。
    *   **验证**：`Hash_A == Hash_B`。

### 18.4.2 防回滚 (Anti-Rollback)
*   **场景**：V1.0 有个严重的 SSH 漏洞，V1.1 修复了。黑客诱导车辆刷回 V1.0 来利用漏洞。
*   **实现**：
    *   在 Fuse 或 RPMB (Replay Protected Memory Block) 中维护一个单调递增计数器 `OTP_VERSION`。
    *   更新包头包含 `PKG_VERSION`。
    *   逻辑：`if PKG_VERSION < OTP_VERSION: Reject Update`。

---

## 18.5 灰度发布与配置管理

**Rule of Thumb**: 永远不要向所有车辆同时推送更新，哪怕你只有 3 辆车。

### 18.5.1 灰度阶段
1.  **Stage 0 (Canary)**: 开发者台架 (HIL)。
2.  **Stage 1 (Dogfooding)**: 开发者实车，仅在封闭道路测试。
3.  **Stage 2 (Early Access)**: 50% 的车辆，必须有人类驾驶员监控。
4.  **Stage 3 (Full Rollout)**: 全量推送。

### 18.5.2 动态配置 (Feature Flags)
将“代码发布”与“功能开启”解耦。
*   OTA 包中包含了新的“激进超车逻辑”，但在 `config.json` 中默认关闭：
    ```json
    {
      "features": {
        "aggressive_overtake": false,
        "use_vla_model_v2": false
      }
    }
    ```
*   当监控到 Stage 1 车辆运行稳定后，云端只需下发一个几 KB 的配置更新包（Config OTA），将开关置为 `true`。

---

## 18.6 自动回滚与健康检查 (Health Check)

回滚不仅是切回旧分区，还需要恢复数据兼容性。

### 18.6.1 判定失败的条件
在 `Tentative` (试运行) 阶段，以下情况应触发回滚：
1.  **Kernel Panic**：Linux 内核崩溃。
2.  **Bootloop**：Systemd 关键服务（如 `nav_stack.service`）在 60秒内重启超过 3 次。
3.  **业务指标失败**：
    *   7V 相机初始化失败`/dev/video` 节点缺失）。
    *   感知模型推理延迟 > 100ms（性能回归）。
    *   定位模块无法输出 Pose。

### 18.6.2 数据兼容性与迁移 (Migration)
如果 V2.0 修改了数据库结构，回滚到 V1.0 时，旧代码可能会崩溃。
*   **策略 A：只增不减**。数据库增加字段，不删除/重命名字段。
*   **策略 B：数据快照**。在升级脚本执行前，对 `/data/db` 进行压缩备份。回滚脚本中包含 `restore_backup` 逻辑。

---

## 18.7 本章小结

1.  **双槽机制 (A/B)** 是唯一可接受的车规级 OTA 方案，它以此换取了存储空间的消耗（主要消耗在 Rootfs）。
2.  **座舱 (Android) 与智驾 (Linux) 需协同**：Android 负责“下载和交互”，Orin 负责“核心计算单元的静默升级”。
3.  **分层更新**：OS 用块差分，App 用 Docker Layer，模型用文件替换。
4.  **信任链**：没有签名的 OTA 包就是给黑客送后门。
5.  **回滚自动化**：依靠看门和业务级健康检查脚本，而不是人工介入。

---

## 18.8 练习题

### 基础题

**Q1: 在 A/B 分区更新中，为什么通常要求 `Rootfs` 是只读的 (Read-Only)？**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：考虑如果 V1.0 运行期间修改了系统文件，升级到 V2.0 再回滚回 V1.0 时会发生什么？
*   **答案**：如果 Rootfs 可写，系统运行期间产生的状态变化（如修改了 `/etc/hosts` 或安装了新 apt 包）在切换分区时会丢失（因为它们只存在于 Slot A，不在 Slot B）。且回滚时，如果不保持纯净状态，可能会因为状态污染导致不可预知的错误。只读系统保证了每次启动的状态一致性。
</details>

**Q2: 你的 VLA 模型文件有 15GB，而你的 4G 流量包很贵。你会采取什么策略来更新模型？**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：模型真的全变了吗？
*   **答案**：
    1.  **结构分离**：模型的主干网络（Backbone）和任务头/适配器（Adapter/Head）分离。通常主干网络很少变，只更新 Adapter。
    2.  **量化差分**：如果必须更新主干，检查是否是量化参数变了。
    3.  **环境感知下载**：仅在车辆连接 Wi-Fi 时下载大文件，4G 下仅下载紧急的安全补丁。
</details>

**Q3: 简述“版本依赖矩阵 (Compatibility Matrix)”在 OTA 中的作用。**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：当 Orin 升级了，座舱没升级，会发生什么？
*   **答案**：由于系统是分布式的（座舱 + 智驾 + MCU），不同模块间存在接口依赖。版本依赖矩阵定义了哪些版本的模块可以共存。例如：Orin V2.0 必须搭配 Cockpit V1.5+。OTA 管理器在执行更新前，必须检查目标版本组合是否在矩阵的白名单中，防止版本不兼容导致通信中断。
</details>

### 挑战题

**Q4: 设计一个针对“线控底盘 MCU”的 OTA 流程，特别考虑到安全性。如果刷写过程中 CAN 总线断了怎么办？**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：MCU 的 RAM 很小，存不下整个固件备份。如果刷一半断了，Bootloader 还能工作吗？
*   **答案**：
    1.  **前提条件**：必须检测车速为 0，挂 P 挡，且电瓶电压 > 12.5V。
    2.  **双区 Flash**：现在的车规级 MCU (如 Infineon Aurix, STM32H7) 通常支持双 Bank Flash。在 Bank 2 刷写新固件，Bank 1 继续运行。刷写完校验通过后，通过修改 Option Bytes 交换启动 Bank。这是最安全的。
    3.  **单区 Flash 兜底**：如果只有单区，Bootloader 必须驻留在受保护的扇区。刷写前先擦除 App 区。如果中断，MCU 重启后会停留在 Bootloader 模式，等待 Orin 再次发起刷写（死循环重试），此时车辆不可行驶，但不会变砖。
</details>

**Q5: 你的自动驾驶车在更新 V2.0 后，能够正常启动，所有进程都活着，健康检查通过。但是，由于 V2.0 的坐标系转换矩阵有个符号错误，导致车辆在第一次转弯时险些冲出道路。这种“逻辑 Bug”无法被传统的 Crash 检测发现。如何设计一套机制来自动回滚这种更新？**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：KPI 监控与影子模式。
*   **答案**：
    1.  **KPI 门禁**：在试运行阶段，定义一组动态 KPI（如：横向偏差 < 30cm，急刹次数 < 1/10km）。如果通过实车运行发现 KPI 显著恶化，触发回滚。
    2.  **影子模式 (Shadow Mode)**：在 V1.0 运行时，后台跑 V2.0 的逻辑（但不控制车）。对比 V1.0 和 V2.0 的输出差异。如果差异过大且 V1.0 表现良好，则判定 V2.0 异常，不下发控制权或阻止更新。
</details>

**Q6: 假设你需要更新 Orin 的 Jetpack 版本（涉及 Kernel 更新），这需要修改分区表和 Bootloader。如果此时发生断电，分区表损坏，车辆将彻底无法启动。如何降低这种风险？**
<details>
<summary>点击展开答案/提示</summary>
*   **提示**：不要动分区表。
*   **答案**：
    1.  **尽量避免重分区**：在项目初期（Chapter 7）就预留足够大的分区空间，后期 OTA 只更新分区内容，不动分区表。
    2.  **多级 Bootloader**：使用链式加载。Primary Bootloader (固化在 SoC 内部 ROM 或 QSPI Flash) 极少更新，它负责加载位于 eMMC/NVMe 上的 Secondary Bootloader。如果 Secondary 坏了，Primary 可以进入恢复模式 (Recovery Mode)。
    3.  **UPS 电源**：在 DIY 环境中，强制要求接外接电源才允许进行涉及 Bootloader 的深层更新。
</details>

---

## 18.9 常见陷阱与错误 (Gotchas)

### 1. 忽略了 `postinst` 脚本的执行时间
*   **现象**：更新包解压很快，但在 `Reboot` 前卡死。
*   **原因**：Debian 包的 `postinst` 脚本在执行耗时操作（如编译内核模块、重构 Docker 数据库），导致超过了 OTA 客户端的超时时间（Timeout），被强制杀掉，导致包安装损坏。
*   **解决**：将耗时操作移至重启后的“首次启动脚本”中执行，或者显著增加超时阈值。

### 2. 用户数据分区的权限爆炸
*   **现象**：更新后，应用崩溃，Log 提示 `Permission denied`。
*   **原因**：更新包中的文件解压到 `/data` 时，UID/GID 发生了变化（例如构建服务器上 user id=1000，车端 user id=1001）。
*   **解决**：在打包时显式指定 owner 为 `root:root`，或者在启动脚本中执行 `chown -R`（慎用，耗时）。

### 3. "它在我的电脑上是好的" —— 依赖泄露
*   **现象**：车端报错 `libnvinfer.so.8: cannot open shared object file`。
*   **原因**：编译机安装了 CUDA 11.4，车端是 11.0。程序隐式依赖了系统库。
*   **解决**：
    *   **静态链接**：尽量静态链接。
    *   **容器化**：这是最推荐的，将所有依赖打入 Docker。
    *   **RPATH**：编时指定 `$ORIGIN`，强制程序去相对路径找库。

### 4. 忽略了外设固件的版本匹配
*   **现象**：Orin 更新成功，但激光雷达/相机不出图。
*   **原因**：新的 SDK 要求传感器固件也升级（例如 GMSL 解串器配置改变），但 OTA 只更了 Orin，没更传感器。
*   **解决**：在驱动初始化阶段检查传感器固件版本。如果不匹配，尝试在线刷写传感器（如果支持），或者报错回滚。

### 5. 证书过期导致全车瘫痪
*   **现象**：一年后，所有车辆同时拒绝 OTA，且无法连接云端。
*   **原因**：内置的 SSL 证书或 OTA 签名公钥过期了。
*   **解决**：
    *   监控证书有效期。
    *   设计一套**紧急后门**（如物理 USB 插入 + 特定密钥文件）来轮换过期的根证书。
