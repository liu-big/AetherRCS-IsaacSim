# AetherRCS PRO — Demo Recordings Showcase

> All demo videos are recorded directly from the live **AetherRCS PRO** dispatch console (`1440×900`, H.264 `yuv420p` + `faststart`) and **NVIDIA Isaac Sim 5.1.0 RTX** native physics viewport (`1280×720`), paired with GitHub-ready `.gif` previews.

## Demo Index

| # | Module | MP4 (HD) | GIF Preview | Highlights |
| :-: | :--- | :---: | :---: | :--- |
| 00 | **全系统实机运行完整演示 (89s)** | [00_live_full_walkthrough.mp4](./00_live_full_walkthrough.mp4) | [GIF](./00_live_full_walkthrough.gif) | 1080p 完整实机桌面录屏（原速 89 秒 + 5 倍速精华 GIF 预览），完整展现大屏与 Isaac Sim 联动 |
| 01 | **2D 战术全局调度 & VDA 5050** | [01_2d_tactical_dispatch.mp4](./01_2d_tactical_dispatch.mp4) | [GIF](./01_2d_tactical_dispatch.gif) | 28×18 全尺寸立库、Isaac 1:1 实时同步（30Hz）、WHCA\* 时空窗路权锁、单车详控与任务队列 |
| 02 | **2.5D 等轴测孪生 & 运行分析** | [02_25d_digital_twin_analytics.mp4](./02_25d_digital_twin_analytics.mp4) | [GIF](./02_25d_digital_twin_analytics.gif) | 2.5D 立体仓储、实时热力图、吞吐量与稼动率趋势图、PLC 自动门联动与事件告警流 |
| 03 | **3D 激光点云 + SLAM + 聚类避障** | [03_3d_lidar_slam_avoidance.mp4](./03_3d_lidar_slam_avoidance.mp4) | [GIF](./03_3d_lidar_slam_avoidance.gif) | 8 机 32 线融合体素点云（4,400+ pt）、93%+ 在线 SLAM 栅格、3D 欧氏聚类框、实时投放 85kg 障碍箱与全队 WHCA\* 绕行 |
| 04 | **NVIDIA Isaac Sim 5.1.0 RTX 3D 物理仿真** | [04_isaac_sim_rtx_3d_physics.mp4](./04_isaac_sim_rtx_3d_physics.mp4) | [GIF](./04_isaac_sim_rtx_3d_physics.gif) | 56m×36m 光追立库全景、48 组三层货架、6 轮工业真机连续弧线过弯与液压举升实体欧标托盘跟车特写 |
| 05 | **多工业场景 & 多规划算法切换** | [05_multi_scene_and_algorithms.mp4](./05_multi_scene_and_algorithms.mp4) | [GIF](./05_multi_scene_and_algorithms.gif) | 汽车焊装智能产线（洁净室双气闸门）、高密度交通管制沙盘（四象限窄桥压测）、WHCA\* / PIBT 实时热切换 |
| 06 | **在线地图编辑 & 故障注入恢复** | [06_map_editor_fault_recovery.mp4](./06_map_editor_fault_recovery.mp4) | [GIF](./06_map_editor_fault_recovery.gif) | 画笔实时绘制动态障碍物触发绕行、单车雷达障碍故障注入告警与一键恢复调度 |

---

## Ready-to-Paste GitHub `README.md` Markdown

### 方式一：直接嵌入 GIF 动图（推入仓库即可自动循环播放）

```markdown
### 1. NVIDIA Isaac Sim 5.1.0 RTX 3D 物理仓储与实体托盘搬运
![Isaac Sim RTX 3D Physics](docs/demos/04_isaac_sim_rtx_3d_physics.gif)

### 2. 2D 战术全局调度（Isaac 1:1 30Hz 同步 + VDA 5050）
![2D Tactical Dispatch](docs/demos/01_2d_tactical_dispatch.gif)

### 3. 2.5D 等轴测数字孪生与实时运行分析
![2.5D Digital Twin](docs/demos/02_25d_digital_twin_analytics.gif)

### 4. 多机 32 线 3D 融合点云 + SLAM + 3D 聚类动态避障
![3D LiDAR SLAM Avoidance](docs/demos/03_3d_lidar_slam_avoidance.gif)

### 5. 多工业场景与 WHCA* / PIBT 规划引擎切换
![Multi-Scene & Algorithms](docs/demos/05_multi_scene_and_algorithms.gif)

### 6. 在线地图编辑、动态封路与单车故障注入恢复
![Map Editor & Fault Recovery](docs/demos/06_map_editor_fault_recovery.gif)
```

### 方式二：直接上传 MP4 到 GitHub Issue / README 编辑器
> 将 `docs/demos/*.mp4`（单文件 0.7–5.3 MB，全部低于 GitHub 10 MB 上传限制）直接拖拽到 GitHub `README.md` 网页编辑框中，GitHub 会自动生成原生高清 `<video>` 播放器。
