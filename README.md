# voxel_map_tools：离线扫描地图处理

输入为 `voxel_slam_sc_scans` v4 地图包（`manifest.yaml`、`scans.yaml` 和逐帧 `scans/*.pcd`）。按最终保存位姿融合 IMU 坐标系扫描，保留 XYZI。不需要 ROS 话题或播放数据包，不修改原地图或建图/定位算法。

```bash
cd /home/gzq/voxel_slam_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select voxel_map_tools --symlink-install
source install/setup.bash
ros2 launch voxel_map_tools process_map.launch.py
```

launch 默认加载包内 `config/default.yaml`，当前输入为 `maps/zoulang1111_sc_map`，结果写入地图包的 `processed/`。修改该 YAML 中的 `input_map` 可切换地图。配置路径可复制到其他位置修改；其中相对输入/输出路径均相对于配置文件。

```bash
# 覆盖已有工具输出
ros2 launch voxel_map_tools process_map.launch.py overwrite:=true
# 使用其他配置
ros2 launch voxel_map_tools process_map.launch.py config:=/完整路径/config.yaml
# 原有命令行方式仍可使用，必须传入 --config
ros2 run voxel_map_tools process_map --config /完整路径/config.yaml
```

已有工具输出默认拒绝覆盖，launch 使用 `overwrite:=true`（命令行方式使用 `--overwrite`）才覆盖；覆盖只处理工具自身的七个已知文件，不删除用户的其他文件。失败时清理临时输出。该程序处理完成即退出，不需要启动建图程序或播放 bag。

## 输出与参数

- `map_full.pcd`：完整地图，默认0.20m体素，不经过地面分支的降采样/离群点滤波。
- `map_nonground.pcd`：去除已知地面上方0.10m及以下点，默认0.20m体素。地面未知区域保留。
- `map_obstacles.pcd`：相对局部地面高度0.30～1.50m，默认0.10m体素。地面未知处不作为可靠障碍。
- `map.pgm`/`map.yaml`：默认0.10m栅格；可靠地面观测为空闲，障碍为占据，其他未知，占据优先。栅格直接使用分类点，不受输出PCD额外降采样影响。
- `statistics.yaml`、`resolved_config.yaml`：处理数量、地面模型覆盖率、失败数量、输出点数、栅格统计、耗时和生效配置。

四个 `outputs.save_*` 分别控制保存。完整参数和注释见 `config/default.yaml`。体素降采样值是**边长**，不是半径；半径滤波另用 `preprocess.radius_*` 参数，默认关闭。输出PCD可以为空，仍保存零点PCD头；部分查看器（包括PCL常规读取器）会拒绝打开空云，请先检查统计中的点数。稀疏体素聚合使用64位空间索引，不因窗口包围盒过大而静默跳过降采样。

## 地面模型

20帧滑窗、步长10帧。重叠仅作为拟合上下文，每帧只进入一次输出核心；窗口首尾截短。窗口内按地图XY的2m小区域加0.5m邻域拟合。低点优先、Z轴方向约束的RANSAC，限制坡度、残差、支持点数量/比例；每个区域保留最低有效候选。先保留各窗口的拟合候选，再将同一位置满足高度/法向一致性的候选按支持点数聚合；冲突高度和法向保留为不同假设，不跨层平均。完成整个序列聚合后，利用全程轨迹选择最低且满足传感器离地范围的地面种子，再按相邻区域公共边界的高度与法向连续性传播；每个分区从通过审核的假设中选择支持最多的一组。不会在窗口内提前丢弃孤立候选，也不会先按点数让天花板替换地面。地面模型不外推到无支持区域，不无条件填未知。随后再流式读取核心扫描，各帧分类一次。

统计 `ground_confirmation: global_after_window_aggregation` 表示使用此流程；`counts.candidate_planes` 是各窗口候选总数，`counts.accepted_planes` 是聚合后通过审核的假设数，`terrain_model_cells` 是最终有可靠地面模型的空间分区数，三者不能直接按旧统计口径比较。

高度是沿地图Z方向到局部地面的**有符号竖直高度**，不是点到平面的无符号距离。地图Z须向上。第一版适用于地面平台/手持、单层含缓坡；不支持多层重叠的导航语义。地面未知点保留到去地面PCD，但不进入障碍高度筛选或空闲区域。低于地面容差带的点不作为空闲证据。

自动估计可能将孤立低平台误判或无法覆盖遮挡/稀疏区域。`ground_model_coverage` 是处理点中有地面模型的比例，不是地面分类准确率。需要检查输出，尤其台阶、屋顶、桌面、坡道及未知区。传感器高度范围是相对各扫描保存的IMU位置；LiDAR/IMU竖直偏移显著时应相应调整。

## Nav2

采用P5 PGM：0占据、254空闲、205未知；YAML `mode: trinary`、`negate: 0`、`occupied_thresh: 0.65`、`free_thresh: 0.196`。原点为地图坐标系XY下界，yaw=0，图像Y已翻转。用 `map.yaml` 加载Nav2地图服务器。

不自动填未知区或膨胀障碍。0.30m以下物体不会进入障碍层，这不是通行性保证；按机器人越障能力调整下限，由Nav2负责机器人外形和膨胀。地面观测稀疏时空闲区域也可能不连通，不会通过臆造空闲格来连通。

## 可选：全序列动态点剔除

在 YAML 中设置 `dynamic_removal.enabled: true` 后运行同一个 launch。当前 `default.yaml` 已开启，关闭时跳过动态剔除；开启时完整 PCD、去地面 PCD、障碍 PCD 和栅格都使用清理后的点。原始 v4 扫描与位姿不会修改。请先用独立 `output_dir` 对照，已有输出仍须显式允许覆盖。

此分支是本工具实现的**长时间跨度射线可见性一致性过滤**，参考 [Removert 的可见性与恢复思想](https://github.com/gisbi-kim/removert)，并参考 [ERASOR 的静态地面恢复思路](https://arxiv.org/abs/2103.04316)；不是上述算法的完整复现，也不是语义行人检测。使用整个序列，不设十帧或十秒的固定观察窗口，与地面拟合 `window.scans` 独立。

1. 先将所有扫描按保存位姿变换到地图系，建立稀疏三维占据体素，并记录各体素出现过的时间桶。
2. 从原始扫描发射测量射线。仅当射线接近已观测体素的实际点均值，且测量返回点明确位于它后方，才增加“原位置已空”的证据。返回点附近留保护余量；遮挡后的区域、无射线区域不作为空闲。
3. 同一时间桶内所有射线只计一次。与占据观测同桶或靠近占据时刻的空闲票作废。最终要求空闲票数、时间跨度和空闲桶占比都满足门限，才判为候选动态体素。使用时间桶而非点数，避免站立时大量重复扫描永久压倒后来证据。
4. 用未清理点云拟合可靠地面，恢复落在地面容差带的候选点，避免掠地射线删掉地面。清理结果统一用于四类输出。地面模型本身先由原始观测建立，未确认的地面仍不能凭空恢复。

关键参数：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `enabled` | true | 当前示例配置开启；设 false 可关闭 |
| `protect_ground` | true | 保留可靠地面上下 `ground.free_height_m` 容差带内的点 |
| `voxel_m` | 0.15 m | 动态判据分辨率，与输出采样和栅格分辨率独立；同一体素内的不同表面可能混合 |
| `ray_tolerance_m` | 0.06 m | 射线到体素实际点均值的最大横向距离，增大会更激进 |
| `endpoint_margin_m` | 0.30 m | 返回点前的保护距离，增大会更保守 |
| `time_bin_sec` | 1 s | 同桶证据合并 |
| `min_free_bins` | 3 | 至少三个不同时间桶的穿透证据 |
| `min_free_span_sec` | 2 s | 空闲证据至少跨两秒 |
| `occupied_time_margin_sec` | 1 s | 占据时间桶及邻近桶保护，按桶数向上取整 |
| `min_free_ratio` | 0.20 | 空闲桶/(空闲桶+占据桶) 最低比例；不是射线数比例 |
| `ray_stride_scans` | 3 | YAML 默认每三帧检查一次射线，但所有帧记录占据，且仍覆盖整个序列 |
| `min_range_m` / `max_range_m` | 0.5 / 30 m | 仅这段射线可提供空闲证据；不删除范围之外未获证据的点 |
| `sensor_origin_imu_m` | [0,0,0] | LiDAR 原点在保存的 IMU 系下的位置，应使用建图外参中的平移 |

例如物体站立十秒，可能有约11个占据桶；之后至少3个合格空闲桶就可能满足0.20比例，不会因站立过十秒而永久标为静态。若长时间站立、之后只得到少量空闲证据，仍可能保留，可检查统计再调整比例和最少空闲桶。始终未移动、移动后从未看到原位置，或一直被遮挡的物体不能可靠删除。

`statistics.yaml.dynamic_removal` 保存候选体素、实际删点、恢复地面点、射线数和证据票数。开启后多次读取原始扫描，耗时与地图规模、射线长度及采样步长相关。V4 已去畸变扫描只提供每帧位姿，射线起点采用该帧 LiDAR 原点的近似；外参、位姿误差、反光玻璃或稀疏细物体都可能造成误判，应对照静态墙、门框和地面，不能以“黑色变少”当作准确率。
