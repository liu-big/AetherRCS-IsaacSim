<div align="center">

# AetherRCS PRO × NVIDIA Isaac Sim 5.1.0

### 工业级 AGV/AMR 集群调度与高保真 3D 物理数字孪生系统
**Industrial AGV/AMR Fleet Dispatch (WHCA\* / PIBT / VDA 5050) & 1:1 NVIDIA Isaac Sim RTX 3D Digital Twin**

[![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![NVIDIA Isaac Sim](https://img.shields.io/badge/NVIDIA%20Isaac%20Sim-5.1.0%20RTX-76B900?logo=nvidia&logoColor=white)](https://developer.nvidia.com/isaac/sim)
[![PhysX 5](https://img.shields.io/badge/Physics-PhysX%205%20Articulation-06b6d4)](#核心物理与运动控制设计)
[![Protocol](https://img.shields.io/badge/Protocol-VDA%205050%20v2.0-8b5cf6)](#api-与工业协议接口)
[![Planning](https://img.shields.io/badge/MAPF-WHCA*%20%7C%20PIBT%20%7C%20WFG-10b981)](#多机路径规划与死锁消解流程)
[![License](https://img.shields.io/badge/License-MIT-f59e0b.svg)](LICENSE)

<br/>

<img src="docs/demos/04_isaac_sim_rtx_3d_physics.gif" width="49%" alt="Isaac Sim RTX 3D Warehouse"/>
<img src="docs/demos/01_2d_tactical_dispatch.gif" width="49%" alt="2D Tactical Dispatch"/>

*左：NVIDIA Isaac Sim 5.1.0 原生 RTX 光追 56m×36m 物理立库与实体托盘举升 ｜ 右：AetherRCS 2D 战术调度台 1:1 实时镜像（30Hz · 误差 ≈ 3cm）*

</div>

---

## 目录

- [项目简介](#项目简介)
- [功能全景思维导图](#功能全景思维导图)
- [全模块实时录屏演示](#全模块实时录屏演示)
- [系统架构与数据流](#系统架构与数据流)
- [多机路径规划与死锁消解流程](#多机路径规划与死锁消解流程)
- [三层闭环 3D 激光避障与 SLAM 聚类流程](#三层闭环-3d-激光避障与-slam-聚类流程)
- [核心物理与运动控制设计](#核心物理与运动控制设计)
- [实测性能指标](#实测性能指标)
- [快速开始](#快速开始)
- [项目目录结构](#项目目录结构)
- [API 与工业协议接口](#api-与工业协议接口)

---

## 项目简介

**AetherRCS PRO** 是一套面向智能立体仓储与柔性制造产线的**全栈 AGV/AMR 集群调度（RCS/FMS）与 3D 物理数字孪生平台**。

区别于纯 2D 网格玩具仿真，本项目将 **毫秒级多机路径规划引擎（WHCA\* / PIBT / WFG）**、**多视角 Web 数字孪生大屏（2D 战术 / 2.5D 等轴测 / 3D 激光点云）** 与 **NVIDIA Isaac Sim 5.1.0 RTX + PhysX 5 真机动力学环境** 完整闭环打通：

- **1:1 全尺寸真实立库对齐**：统一运行于 **28×18 格（56m × 36m）** 工业级智能立体仓储中心，涵盖 48 组三层钢结构货架、单向高速环道、4 座入库月台、4 座出库月台、5 座拣选工位、4 座快充桩、8 个待命位与 3 道 PLC 自动防火门。
- **8 台 6 轮工业真机实体搬运**：6 台潜伏顶升 AGV + 2 台平衡重无人叉车 AMR（基于 PhysX 5 刚体关节与电动液压升降机构），全自主叉取、举升、运送并卸载 10 组真实 3D 欧标木托盘与货箱。
- **全仓 32 线 3D 激光融合感知**：8 台真机搭载无遮挡 32 线 RTX LiDAR（Hesai XT-32 同构），世界坐标系 6 帧融合体素点云（4,400+ pt）、在线 2D 占据栅格 SLAM（覆盖率 93%+）与网格加速 3D 欧氏聚类（语义区分 `STORAGE_RACK` / `AGV` / `PALLET` / `OBSTACLE_CRATE`）。
- **零卡顿丝滑巡航与三层动态避障**：中置高附着双驱 + 四角低阻万向 6 轮工业悬挂、3 格前瞻 Pure-Pursuit 连续弧线过弯、投放 85kg 物理障碍箱后 2 秒内 3D 聚类自动建图并同步 2D/2.5D 触发全队 WHCA\* 绕行。

---

## 功能全景思维导图

```mermaid
mindmap
  root((AetherRCS PRO))
    多机调度与算法引擎
      WHCA* 时空窗预约
      PIBT 优先级继承回溯
      A* 动态路权锁
      Reverse-BFS 启发式缓存
      WFG 等待图死锁解除
      多因子派单与智能回库
    四视角 1:1 数字孪生
      2D 战术调度视图
      2.5D 等轴测立体视图
      3D 多机融合激光点云视图
      Isaac Sim 5.1.0 原生 RTX 3D
      30Hz WebSocket + 60FPS 插值
    Isaac Sim 物理与运动控制
      56m × 36m 全尺寸 PBR 立库
      6 轮工业悬挂防打滑机构
      PrismaticJoint 液压举升托盘
      3 格前瞻 Pure-Pursuit 连续过弯
      自主防堵转微操脱困恢复
    32 线 3D 感知与避障闭环
      8 机分帧轮询 RTX LiDAR
      世界系 3D 体素点云融合
      在线 2D 对数几率 SLAM
      3D 欧氏聚类语义边界框
      全 360° 三扇区比例减速与 DWA
      动态障碍 TTL 自动过期建图
    工业标准与运维工坊
      VDA 5050 v2.0 协议遥测/下单
      3 套高密度工业预设场景
      在线画笔地图编辑器
      SQLite 持久化与 JSON 导入导出
      单车故障注入与全局急停 E-STOP
```

---

## 全模块实时录屏演示

> 以下所有 GIF 均直接截取自系统实机运行画面；点击标题右侧链接可查看原始无损高清 H.264 `.mp4`（`1920×1080` / `1440×900` / `1280×720`）。完整索引参见 [docs/demos/README.md](docs/demos/README.md)。

### 0. 全系统实机运行完整演示（[1080p 完整版 89s MP4](docs/demos/00_live_full_walkthrough.mp4)）
> 实机桌面完整操作录屏（5 倍速全流程精华预览，点击上方链接播放 89 秒原速 1080p 高清完整版）：涵盖多视角无缝切换、实时调度大屏与 Isaac Sim 5.1.0 RTX 桌面端同步联调全过程。

[![Full Live Walkthrough](docs/demos/00_live_full_walkthrough.gif)](docs/demos/00_live_full_walkthrough.mp4)

---

### 1. NVIDIA Isaac Sim 5.1.0 原生 RTX 光追 3D 物理仿真（[高清 MP4](docs/demos/04_isaac_sim_rtx_3d_physics.mp4)）
> 56m×36m 全尺寸立库全景环绕 + 6 轮潜伏顶升 AGV 举升实体欧标托盘高速穿行跟车特写，全程无桌面遮挡 GPU 直出渲染。

![Isaac Sim RTX 3D Physics](docs/demos/04_isaac_sim_rtx_3d_physics.gif)

---

### 2. 2D 战术全局调度 + Isaac 1:1 实时同步 + VDA 5050（[高清 MP4](docs/demos/01_2d_tactical_dispatch.mp4)）
> 顶栏绿色 **`Isaac 1:1 同步 · 29Hz`** 状态指示，展示 8 台真机连续运动轨迹、WHCA\* 动态路权锁、右侧单车详控与 **VDA 5050 v2.0 实时 JSON 报文** 以及实时搬运任务队列。

![2D Tactical Dispatch](docs/demos/01_2d_tactical_dispatch.gif)

---

### 3. 2.5D 等轴测数字孪生 + 实时运行分析与热力图（[高清 MP4](docs/demos/02_25d_digital_twin_analytics.mp4)）
> 2.5D 立体货架矩阵与发光快充湾、拥堵热力图叠加、右侧实时吞吐量/稼动率双曲线图表、PLC 自动门感应状态与事件告警流。

![2.5D Digital Twin](docs/demos/02_25d_digital_twin_analytics.gif)

---

### 4. 8 机 32 线融合 3D 激光点云 + SLAM + 3D 聚类动态避障（[高清 MP4](docs/demos/03_3d_lidar_slam_avoidance.mp4)）
> 交互式 3D 轨道视角浏览 4,400+ 体素融合点云、94% 在线 SLAM 占据栅格与 3D 欧氏聚类框；支持透视/俯视/单机 360° 视角切换，并演示现场点击 **「投放 85kg 实体箱」** 后 3D 聚类 2 秒内精准识别并触发全队 WHCA\* 绕行。

![3D LiDAR SLAM Avoidance](docs/demos/03_3d_lidar_slam_avoidance.gif)

---

### 5. 多工业场景与 WHCA\* / PIBT 规划引擎实时热切换（[高清 MP4](docs/demos/05_multi_scene_and_algorithms.mp4)）
> 展示在 **汽车焊装智能产线**（洁净室双气闸门瓶颈）与 **高密度交通管制沙盘**（四象限窄桥与中心环岛压测）之间一键切换，并在运行中动态热切换 `WHCA*` 与 `PIBT` 规划引擎。

![Multi-Scene & Algorithms](docs/demos/05_multi_scene_and_algorithms.gif)

---

### 6. 在线地图编辑器 + 动态封路绕行 + 单车故障注入与一键恢复（[高清 MP4](docs/demos/06_map_editor_fault_recovery.mp4)）
> 启用画笔编辑模式在通道上实时绘制临时障碍触发邻近 AGV 立即改道；随后选中单车注入「激光雷达安全避障急停」故障（红色告警卡片 + VDA 5050 `SERVICE` 状态）并一键复位恢复运行。

![Map Editor & Fault Recovery](docs/demos/06_map_editor_fault_recovery.gif)

---

## 系统架构与数据流

系统采用 **物理仿真层 — 调度镜像层 — 实时渲染层** 解耦架构，既可独立运行纯软件多场景压测，又可在检测到本地 Isaac Sim 5.1.0 桥接端口（`:8766`）后无缝进入 **1:1 厘米级物理数字孪生同步模式**：

```mermaid
flowchart LR
    subgraph ISAAC["NVIDIA Isaac Sim 5.1.0 RTX (:8766)"]
        P5["PhysX 5 6轮工业真机<br/>8x AGV/Forklift + 10x 实体托盘"]
        LIDAR["8x 32线 RTX LiDAR<br/>轮询分帧扫描 (15Hz/机)"]
        PERC["MultiRobotPerception3D<br/>体素融合 + 2D SLAM + 3D 欧氏聚类"]
        CTRL["3格前瞻 Pure-Pursuit<br/>+ 三扇区避障 + WHCA* 交通管制"]
        P5 --> LIDAR --> PERC --> CTRL --> P5
    end

    subgraph BACKEND["AetherRCS 调度核心 (:8765 · aiohttp)"]
        MIRROR["25Hz 数字孪生镜像同步<br/>/api/physics/mirror"]
        SIM["FleetSimulation 引擎<br/>WHCA* / PIBT / WFG / 充电 / 泊车"]
        VDA["VDA 5050 v2.0 网关<br/>REST API & Reverse Proxy"]
        DB[("SQLite 持久化<br/>自定义地图 & KPI 历史")]
        MIRROR --> SIM
        SIM <--> DB
        VDA <--> SIM
    end

    subgraph FRONTEND["Web 数字孪生大屏 (60 FPS · Zero-Build)"]
        V2D["2D 战术视图<br/>路径 / 路权锁 / 扇区 / 热力图"]
        V25D["2.5D 等轴测孪生<br/>立体货架 / 自动门 / 趋势图表"]
        V3D["3D 激光点云工作台<br/>4400pt 体素 / SLAM / 聚类框"]
        EDIT["地图工坊 & 单车详控<br/>画笔编辑 / 故障注入 / VDA JSON"]
    end

    ISAAC -- "HTTP JSON (2KB @ 25Hz)" --> MIRROR
    ISAAC -- "点云 / SLAM / 聚类 (/api/physics/*)" --> VDA
    BACKEND -- "WebSocket 30Hz 快帧 + 4Hz 辅帧" --> FRONTEND
    FRONTEND -- "操控 / 投放障碍 / 急停指令" --> VDA
```

---

## 多机路径规划与死锁消解流程

AetherRCS 调度内核在 [backend/algorithms.py](backend/algorithms.py) 中实现了工业级低延迟 MAPF 引擎，单帧 8–10 机联合规划耗时仅 **0.04–0.15 ms**：

```mermaid
flowchart TD
    START(["调度周期触发 (20Hz / 事件驱动)"]) --> CACHE["Reverse-BFS 距离表缓存<br/>DistanceTableCache (O(1) 启发式查询)"]
    CACHE --> PRIO["动态优先级排序<br/>急停/载货 > 急单 > 等待时长 > 剩余距离"]
    PRIO --> ALGO{"选择规划引擎"}

    ALGO -->|"WHCA*"| WHCA["时空窗预约 A* (Window=10)<br/>防顶点冲突 + 防边对向交换 + 掉头惩罚"]
    ALGO -->|"PIBT"| PIBT["优先级继承与递归回溯<br/>高优车推挤低优车主动让路"]
    ALGO -->|"Traffic Lock"| LOCK["空间 A* + 动态单元格路权锁"]

    WHCA --> WFG["构建等待图 (Wait-For Graph)<br/>DFS 检测环路死锁 (A→B→C→A)"]
    PIBT --> WFG
    LOCK --> WFG

    WFG -->|"存在死锁环"| RESOLVE["自动选定环内低优车辆<br/>搜索安全避让格 (Yield Hold) 破环"]
    WFG -->|"无死锁"| PIPE["3 格前瞻路权流水线<br/>reserved_queue (最多锁定前方 6m)"]
    RESOLVE --> PIPE

    PIPE --> ANTI{"单车等待 > 0.45s ?"}
    ANTI -->|"是"| REROUTE["清空陈旧路径<br/>立即切换并行空闲巷道"]
    ANTI -->|"否"| TRACK["Pure-Pursuit 连续弧线追踪<br/>按曲率平滑调速，90° 过弯不刹停"]
    REROUTE --> TRACK
```

---

## 三层闭环 3D 激光避障与 SLAM 聚类流程

在 [isaac_sim/perception.py](isaac_sim/perception.py) 与 [isaac_sim/isaac_fleet_sim.py](isaac_sim/isaac_fleet_sim.py) 中，系统构建了 **近距 3D 雷达净空 + 全局 3D 欧氏聚类建图 + 防堵转自主脱困** 三层闭环避障体系：

```mermaid
sequenceDiagram
    autonumber
    participant User as 用户 / 控制台
    participant PhysX as Isaac Sim PhysX 5
    participant LiDAR as 8x 32线 RTX LiDAR
    participant Perc as 3D 感知与聚类引擎
    participant Map as WHCA* 地图 & 2D/2.5D 镜像

    User->>PhysX: 点击「投放 85kg 实体箱」
    PhysX-->>LiDAR: 刚体箱落入行进通道 (0.88×0.88×1.15m)
    LiDAR->>Perc: 轮询分帧采集 32 线 3D 点云 (全 360° 6 帧缓冲)

    par 第一层：单机实时三扇区避障
        Perc->>PhysX: 计算前/左/右净空 (过滤已知静态墙/货架)
        PhysX->>PhysX: 比例平稳降速 + DWA 向空旷侧微调转向
    and 第二层：全局 3D 欧氏聚类建图
        Perc->>Perc: 0.40m 网格连通聚类 + 语义分类 (OBSTACLE_CRATE)
        Perc->>Map: 连续多帧时序确认 → 写入 TEMP_OBSTACLE (带 20s TTL)
        Map->>User: WebSocket 实时广播 map_update (2D/2.5D 同步高亮)
    end

    Map->>PhysX: 失效缓存并刷新受影响车辆队列，触发全队 WHCA* 绕行
    Note over PhysX,Map: 第三层兜底：若局部堵转 >1.3s，自动短距弧线倒车脱困重规划，绝不永久锁死干道
```

---

## 核心物理与运动控制设计

针对早期 4 轮方轴距仿真中普遍存在的**转向打滑空转、逐格刹停顿挫、转角误触发急停**三大工程痛点，项目在 [isaac_sim/robot_builder.py](isaac_sim/robot_builder.py) 与 [isaac_sim/isaac_fleet_sim.py](isaac_sim/isaac_fleet_sim.py) 进行了深度物理调优：

1. **真实工业 6 轮悬挂构型（MiR250 / 海康 Q3 同构）**
   - 传统方轴距各向同性 4WD 在原地或小半径转向时，四角横向滑动阻力矩大于驱动力矩，极易导致车轮高速空转而车身纹丝不动。
   - 本项目在 USD 中采用 **2 只中置高附着驱动轮（$\mu_s=1.45, \mu_d=1.25$，最大驱动力矩 `2400`）+ 4 只四角低阻力万向支撑轮（$\mu_s=0.015$）** 的真实工业底盘物理参数，兼顾四点防倾覆稳定性与零阻力丝滑转向。
2. **连续弧线 Pure-Pursuit 与提前切格交接**
   - 每台车流水线锁定前方 3 格（6 米），当距当前目标格 `< 1.0m` 或已平滑切入下一格 `< 1.45m` 时无停顿交接，按前瞻点混合插值画弧通过弯道；仅在 `|yaw_err| > 105°` 真正掉头时原地旋转，其余 90° 弯道均按曲率 $\cos(0.62 \cdot \Delta\psi)$ 连续高速压弯。
3. **无遮挡 32 线雷达安装与动静分层过滤**
   - 将 Hesai XT-32 光学原点精确抬升至雷达罩顶面之上（潜伏车 `z=0.88m`、叉车 `z=1.60m`），避免自遮挡；在安全区判定中将已知静态墙/货架与动态障碍分离，消除高速绕货架转弯与穿越防火门时的幽灵急停。

---

## 实测性能指标

在 **Ubuntu 22.04 + Intel Core Ultra 7 270K + NVIDIA RTX 4090 (48 GB)** 上连续实测数据：

| 指标项 | 实测结果 | 说明 |
| :--- | :---: | :--- |
| 仿真场景规模 | **56m × 36m (28×18 格)** | 48 组三层货架 + 3 道 PLC 自动门 + 13 个交互工位/月台 |
| 2D / 2.5D / 3D 坐标对齐误差 | **0.000 – 0.016 格 (≤ 3 cm)** | 25–30Hz 实时数字孪生镜像 |
| WHCA\* 8 机单帧规划耗时 | **0.08 – 0.13 ms** | 含反向 BFS 缓存与 WFG 死锁检测 |
| 6 轮真机稳态巡航速度 | **1.48 – 1.94 m/s** | 潜伏车 1.90 m/s · 叉车 1.55 m/s · 连续压弯 0 停顿 |
| 实体托盘搬运吞吐 | **420 – 660 单/时** | 连续稳定运行累计完成 **424+ 托** 真实物理交付 |
| 32 线融合点云 & 在线 SLAM | **4,400+ 体素点 · 93.6% 覆盖** | 8 机世界系融合 + 19–22 个 3D 语义聚类框 |
| 投放 85kg 障碍箱闭环绕行 | **≤ 2.0 秒全队重规划** | 3D 聚类检出 → 同步 2D/2.5D 地图 → WHCA\* 绕行 |
| 自动化回归测试 | **100% PASS** | 零碰撞、零原地路径、零自阻塞、优雅泊车回库 |

---

## 快速开始

### 1. 环境要求

- **Web 调度控制台（跨平台 / 无需 GPU 也可独立运行）**：
  - Python 3.10+、`aiohttp`
- **NVIDIA Isaac Sim 5.1.0 3D 物理仿真（可选，需 NVIDIA RTX GPU）**：
  - Ubuntu 22.04 + NVIDIA Driver 535+ + [NVIDIA Isaac Sim 5.1.0](https://developer.nvidia.com/isaac/sim)（默认安装路径 `/home/hi/Isaac-Sim`，可按需修改 [start_isaac_sim.sh](start_isaac_sim.sh)）

### 2. 安装依赖并运行单元测试

```bash
git clone git@github.com:liu-big/AetherRCS-IsaacSim.git
cd AetherRCS-IsaacSim

pip install aiohttp numpy

# 运行完整自动化验证套件（校验 3 套预设、Isaac 镜像同步、WHCA*/PIBT/路权锁零碰撞）
python3 tests/test_system.py
```

### 3. 启动系统

#### 方式 A：完整启动「AetherRCS 大屏 + NVIDIA Isaac Sim 5.1.0 3D 真机物理」

```bash
# 终端 1：启动 AetherRCS Web 调度与数字孪生控制台 (http://localhost:8765)
./start.sh

# 终端 2：启动 NVIDIA Isaac Sim 5.1.0 RTX 56m×36m 8机物理立库 (桥接端口 :8766)
./start_isaac_sim.sh --port 8766
```

启动完成后打开浏览器访问 **`http://localhost:8765`**，顶栏自动亮起绿色 **`Isaac 1:1 同步 · 30Hz`**，即可在 **2D 战术 / 2.5D 孪生 / 3D 激光点云** 三视图与原生 RTX 3D 窗口之间实时联动操作。

#### 方式 B：仅启动纯软件多场景调度控制台（无 GPU 环境）

```bash
./start.sh
```

打开 `http://localhost:8765` 即可自由体验三大工业场景（智能立体仓储中心 / 汽车焊装智能产线 / 高密度交通管制沙盘）、算法切换、在线地图编辑与 VDA 5050 下单。

---

## 项目目录结构

```text
AetherRCS-IsaacSim/
├── backend/                     # AetherRCS 核心调度与服务端
│   ├── algorithms.py            # WHCA*、PIBT、A*路权锁、Reverse-BFS缓存、WFG死锁解除
│   ├── map_manager.py           # 28×18 三大工业场景拓扑与单向交通规则
│   ├── models.py                # AGV/任务/外设模型与 VDA 5050 v2.0 序列化
│   ├── simulation.py            # 30Hz 实时仿真引擎 + Isaac Sim 1:1 镜像同步器
│   ├── server.py                # aiohttp WebSocket / REST / VDA 5050 / Isaac 反向代理
│   └── storage.py               # SQLite 地图与 KPI 持久化
├── isaac_sim/                   # NVIDIA Isaac Sim 5.1.0 RTX 3D 物理与感知模块
│   ├── isaac_fleet_sim.py       # 56m×36m PBR立库、8机调度、Pure-Pursuit、RTX录屏接口
│   ├── robot_builder.py         # 程序化 USD 6轮潜伏AGV/叉车关节与欧标托盘构建器
│   └── perception.py            # 32线世界系体素融合、2D SLAM、3D欧氏聚类与三扇区避障
├── frontend/                    # 零构建 60FPS Web 数字孪生大屏
│   ├── index.html               # 控制台主界面
│   ├── css/style.css            # 暗夜工业控制室视觉样式
│   └── js/
│       ├── app.js               # 30Hz WebSocket 遥测消费、交互控制与 VDA 5050 面板
│       ├── renderer.js          # Canvas 2D 战术 + 2.5D 等轴测 60FPS 插值渲染器
│       ├── physics_view.js      # 交互式 3D 融合点云 / SLAM 栅格 / 3D 聚类框渲染器
│       └── charts.js            # 实时吞吐量与车队稼动率趋势图
├── docs/demos/                  # 6 大核心模块高清 MP4 与 GitHub GIF 演示资产
├── tests/test_system.py         # 自动化算法与系统回归测试
├── start.sh                     # 启动 Web 调度台 (:8765)
└── start_isaac_sim.sh           # 启动 Isaac Sim 5.1.0 RTX 物理仿真 (:8766)
```

---

## API 与工业协议接口

| 接口 | 方法 | 说明 |
| :--- | :---: | :--- |
| `/ws` | `WS` | 30Hz 轻量遥测帧 (`tick`) + 4Hz 辅助帧 (`aux`) + 动态地图广播 (`map_update`) |
| `/api/state` | `GET` | 获取当前完整地图、车队、任务与 KPI 快照 |
| `/api/map/preset` | `POST` | 切换工业场景 (`smart_warehouse` / `smart_factory` / `traffic_stress`) |
| `/api/sim/control` | `POST` | 启停、倍速、急停 (`e_stop`)、规划引擎 (`whca_star` / `pibt` / `traffic_lock`) |
| `/api/agv/{id}/vda5050` | `GET` | 获取单车标准 **VDA 5050 v2.0** 状态报文 |
| `/api/vda5050/order` | `POST` | 按 VDA 5050 标准格式向调度系统下发搬运订单 |
| `/api/physics/telemetry` | `GET` | 获取 Isaac Sim 32 线融合点云 (`mode=global/single`)、SLAM 栅格与 3D 聚类框 |
| `/api/physics/mirror` | `GET` | 超轻量 (~2KB) 25Hz 1:1 位置/载荷/动态障碍镜像快照 |
| `/api/physics/drop_crate` | `POST` | 在选中车辆前方动态投放 85kg PhysX 实体障碍箱，验证 3D 聚类闭环绕行 |
| `/api/physics/camera` | `POST` | 远程切换 Isaac Sim 桌面镜头 (`overview` / `follow`) |
| `/api/physics/record` | `POST` | 触发 Isaac Sim 原生 RTX 1280×720 电影级自动运镜 MP4 录制 |

---

## License

本项目基于 [MIT License](LICENSE) 开源，欢迎 Star、Fork 与交流工业 AGV/AMR 调度与 Isaac Sim 仿真技术。
