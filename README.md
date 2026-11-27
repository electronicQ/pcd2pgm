# voxel_map_tools：离线扫描地图处理

输入为 `voxel_slam_sc_scans` v4 地图包（`manifest.yaml`、`scans.yaml` 和逐帧 `scans/*.pcd`）。按最终保存位姿融合 IMU 坐标系扫描，保留 XYZI。不需要 ROS 话题或播放数据包，不修改原地图或建图/定位算法。

首次部署须先按[FreeDOM依赖补丁说明](third_party/patches/README.md)准备依赖；直接克隆未经适配的上游FreeDOM不能提供本工具所需的共享库接口。

```bash
cd /home/gzq/voxel_slam_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to voxel_map_tools --symlink-install
source install/setup.bash
ros2 launch voxel_map_tools process_map.launch.py
```

launch 默认加载室外配置 `config/default.yaml`，输入为 `maps/mutifastliosam_sc_map`；室内配置为 `config/default_indoor.yaml`，输入为 `maps/zoulang1111_sc_map`。两套结果均写入各自地图包的 `processed/`，已有输出默认拒绝覆盖。

| 设置 | 室外 `default.yaml` | 室内 `default_indoor.yaml` |
|---|---|---|
| 地面空间分区 | 2×2 m | 4×4 m |
| 四周余量 / 实际拟合范围 | 0.5 m / 3×3 m | 0.5 m / 5×5 m |
| 内点支持比例 | 10% | 10% |
| 障碍相对高度 | 0.10～1.50 m | 0.20～1.50 m |
| 扫描窗口 / 步长 | 20 / 10帧 | 20 / 10帧 |

两套保留原默认 `ground.mode: global_partitioned`（跨窗口全局确认）。A1实验使用 `window_partitioned`，只在窗口内确认；切换场景配置不自动切换确认模式。其他FreeDOM、轨迹种子、连续性、地面保护及栅格参数相同。修改所选配置的 `input_map` 可切换输入；相对路径均相对于配置文件。

```bash
# 覆盖已有工具输出
ros2 launch voxel_map_tools process_map.launch.py overwrite:=true
# 使用室内默认配置
ros2 launch voxel_map_tools process_map.launch.py config:=/home/gzq/voxel_slam_ws/src/voxel_map_tools/config/default_indoor.yaml
# 使用其他配置
ros2 launch voxel_map_tools process_map.launch.py config:=/完整路径/config.yaml
# 原有命令行方式仍可使用，必须传入 --config
ros2 run voxel_map_tools process_map --config /完整路径/config.yaml
```

已有工具输出默认拒绝覆盖，launch 使用 `overwrite:=true`（命令行方式使用 `--overwrite`）才覆盖；覆盖只处理工具自身的七个已知文件和可选的cleaned_scan_map地图包；地图包有额外用户文件时拒绝替换。失败时清理临时输出。该程序处理完成即退出，不需要启动建图程序或播放 bag。

## 输出与参数

- `map_full.pcd`：完整地图，默认0.20m体素，不经过地面分支的降采样/离群点滤波。
- `map_nonground.pcd`：去除已知地面上方0.10m及以下点，默认0.20m体素。地面未知区域保留。
- `map_obstacles.pcd`：默认室外相对局部地面高度0.10～1.50m，室内0.20～1.50m，默认0.10m体素。地面未知处不作为可靠障碍。
- `map.pgm`/`map.yaml`：默认0.10m栅格；可靠地面观测为空闲，障碍为占据，其他未知，占据优先。栅格直接使用分类点，不受输出PCD额外降采样影响。
- `statistics.yaml`、`resolved_config.yaml`：处理数量、地面模型覆盖率、失败数量、输出点数、栅格统计、耗时和生效配置。

四个 `outputs.save_*` 分别控制保存。完整参数和注释见 `config/default.yaml`。体素降采样值是**边长**，不是半径；半径滤波另用 `preprocess.radius_*` 参数，默认关闭。输出PCD可以为空，仍保存零点PCD头；部分查看器（包括PCL常规读取器）会拒绝打开空云，请先检查统计中的点数。稀疏体素聚合使用64位空间索引，不因窗口包围盒过大而静默跳过降采样。

## 地面模型

20帧滑窗、步长10帧。重叠仅作为拟合上下文，每帧只进入一次输出核心；窗口首尾截短。窗口内按地图XY分区拟合，室外默认2m、室内默认4m，均加0.5m邻域余量；两套支持比例均为10%。低点优先、Z轴方向约束的RANSAC，限制坡度、残差、支持点数量/比例；每个区域保留最低有效候选。先保留各窗口的拟合候选，再将同一位置满足高度/法向一致性的候选按支持点数聚合；冲突高度和法向保留为不同假设，不跨层平均。完成整个序列聚合后，利用全程轨迹选择最低且满足传感器离地范围的地面种子，再按相邻区域公共边界的高度与法向连续性传播；每个分区从通过审核的假设中选择支持最多的一组。不会在窗口内提前丢弃孤立候选，也不会先按点数让天花板替换地面。地面模型不外推到无支持区域，不无条件填未知。随后再流式读取核心扫描，各帧分类一次。

统计 `ground_confirmation: global_after_window_aggregation` 表示使用此流程；`counts.candidate_planes` 是各窗口候选总数，`counts.accepted_planes` 是聚合后通过审核的假设数，`terrain_model_cells` 是最终有可靠地面模型的空间分区数，三者不能直接按旧统计口径比较。

高度是沿地图Z方向到局部地面的**有符号竖直高度**，不是点到平面的无符号距离。地图Z须向上。第一版适用于地面平台/手持、单层含缓坡；不支持多层重叠的导航语义。地面未知点保留到去地面PCD，但不进入障碍高度筛选或空闲区域。低于地面容差带的点不作为空闲证据。

自动估计可能将孤立低平台误判或无法覆盖遮挡/稀疏区域。`ground_model_coverage` 是处理点中有地面模型的比例，不是地面分类准确率。需要检查输出，尤其台阶、屋顶、桌面、坡道及未知区。传感器高度范围是相对各扫描保存的IMU位置；LiDAR/IMU竖直偏移显著时应相应调整。

## Nav2

采用P5 PGM：0占据、254空闲、205未知；YAML `mode: trinary`、`negate: 0`、`occupied_thresh: 0.65`、`free_thresh: 0.196`。原点为地图坐标系XY下界，yaw=0，图像Y已翻转。用 `map.yaml` 加载Nav2地图服务器。

不自动填未知区或膨胀障碍。当前0.10m以下物体不会进入障碍层，这不是通行性保证；按机器人越障能力调整下限，由Nav2负责机器人外形和膨胀。地面观测稀疏时空闲区域也可能不连通，不会通过臆造空闲格来连通。

## 动态清理：默认 FreeDOM

默认使用26邻域、0.10 m粗体素（细体素同为0.10 m）、地面保护±0.10 m；室外障碍高度0.10～1.50 m、室内0.20～1.50 m，栅格0.10 m。

`default.yaml` 使用 `dynamic_removal.backend: freedom`，直接链接工作空间 `src/FreeDOM` 的算法库，顺序输入全部扫描与保存位姿，不启动额外节点或播放 bag。算法来自 [FreeDOM](https://github.com/LC-Robotics/FreeDOM)，保留上游 MIT 许可，需与本包一起编译。地面模型、障碍高度及三态栅格规则沿用原流程。

FreeDOM 维护较粗的自由空间与较细的静态子体素，通过射线、深度图射线增强及历史观测更新状态。原生 `static_map_point.pcd` 是整张地图每个静态子体素的一个代表点，`static_map_voxel.pcd` 是相同子体素的中心。本工具在全序列结束后查询最终静态子体素状态，筛选**原始扫描 XYZI**，再按各输出参数聚合，因此输出点数和评测结果不能直接等同于原生代表点地图。它不是逐点语义真值，同一空间子体素可混有不同时间的原始点。

超出 `freedom.sensor_*` 测距或地图Z高度范围的原始点保守保留，统计为 `out_of_scope_retained_points`；这些点不属于已完成清理的范围。设 `enabled: false` 可关闭动态清理。当前速腾默认 `protect_ground: true`，与旧方案一致，额外恢复可靠地面带内点；这是本工具的后处理，须独立检查是否恢复动态点，不能当作FreeDOM原生结果。SemanticKITTI冻结实验配置仍保持各次记录的原值。

当前配置视场为速腾16线：水平360°、垂直±15°。换雷达须调整视场、线数及外参。`sensor_origin_imu_m`、`sensor_rotation_imu_xyzw` 定义 LiDAR→扫描保存IMU系外参，四元数顺序 x,y,z,w；程序将扫描转回LiDAR局部系，并同步转换位姿。KITTI HDL64示例见 `config/semantickitti.yaml`，不能直接套用到16线或Avia。

| 参数 | 当前默认值 | 含义 |
|---|---:|---|
| `freedom.sub_voxel_m` | 0.10 m | 静态细体素边长，与输出采样独立 |
| `freedom.voxel_depth` | 0 | 允许 0～4；粗体素边长为细体素边长的 2^depth 倍，0 表示两者相等 |
| `freedom.block_depth` | 5 | 索引块为细体素的2^5倍 |
| `freedom.counts_to_free` | 3 | 自由空间计数阈值，不是旧算法的时间桶数 |
| `freedom.conservative_connectivity` | 26 | 保守邻域，支持0/6/18/26；0仅检查当前体素，不要求邻居空闲 |
| `freedom.counts_to_revert` | 20 | 占据状态反转阈值 |
| `freedom.threads` | 4 | 内部线程数，输入扫描仍按顺序逐帧整合 |
| `freedom.raycast_enhancement` | true | 基于实际雷达视场增强射线 |
| `freedom.sensor_min_range_m` / `sensor_max_range_m` | 0.2 / 80 m | 处理范围，范围外保留 |
| `freedom.enhancement_max_range_m` | 30 m | 增强射线范围，真实返回射线可到80m |

位姿、外参误差、反射、遮挡或错误视场可能造成误判。一直被遮挡且没有可靠自由空间证据的物体可能残留。本功能不重新去畸变或估计位姿。

## 旧后端与性能统计

`backend: raycast` 保留原时间桶射线后端，方便复现历史每3帧/每帧、缓存与多线程实验。历史 YAML 包含 `dynamic_removal` 但没有 `backend` 时按旧后端解释；新配置应显式填写后端。

旧后端使用 `voxel_m`、`ray_tolerance_m`、`endpoint_margin_m`、`min_range_m`、`max_range_m`、`time_bin_sec`、`min_free_bins`、`min_free_ratio`、`min_free_span_sec`、`occupied_time_margin_sec`、`ray_stride_scans`、`ray_optimization`、`ray_threads`。全部帧记录命中，按步长选择射线，占据时间邻域保护空闲票；票数、跨度、比例均须通过。缓存与按时间桶并行不改变其判定。这些参数不控制 FreeDOM。

`statistics.yaml.dynamic_removal` 标明后端、输入点数、范围外保留数、候选/实际删点数及恢复地面点数。`timings_sec` 为互不重叠的流程阶段墙钟时间。FreeDOM的 `dynamic_freedom` 含读取、转换及整合，`dynamic_decision` 含读取及掩码生成；内部 `integration_sec`、`classification_sec` 不能与它们重复相加。`io` 为已包含的读取/变换子计时，`resources` 为进程CPU与峰值RSS。原始点掩码每个有限点占1字节，另需 FreeDOM地图和滑窗内存。

当前障碍下限0.10m与空闲上限0.10m共享边界，占据优先。输出PCD采样不改变栅格证据。比较耗时应固定后端、处理范围、输出开关和分类参数。

## 导出动态清理后的逐帧定位地图

```yaml
outputs:
  save_cleaned_scans: true # 默认false；独立于四类原有输出开关。
```

启用后，在`output_dir/cleaned_scan_map/`保存一个可独立加载的V4地图包：

```text
processed/                     # output_dir为空时的默认处理输出
  map_full.pcd                 # 其余输出是否保存由各自开关决定
  ...
  cleaned_scan_map/
    manifest.yaml
    scans.yaml
    scans/0.pcd
    scans/1.pcd
    ...
```

原扫描已经由建图前端去畸变，本功能不会再次去畸变。它按所选后端的全序列动态判定删除点（仅开启protect_ground时恢复可靠地面），保留地面和其它静态点；每帧仍在原IMU坐标系，不额外降采样，帧编号/时间戳/会话和优化位姿保持不变。复制位姿元数据是为了新地图可独立使用，未重新估计位姿；点数和局部包围盒按新点云更新，保留原地图导出leaf_size_m。关闭动态清理时，导出有限坐标点的逐帧副本。

导出不受完整/去地面/障碍PCD采样大小、分类预处理采样和半径滤波影响。动态地面保护仍使用当前地面拟合参数。若某帧清理后为空，当前定位加载器不接受这种地图，因此整个导出报错并清理临时结果；不会静默恢复动态点或重排帧。非有限XYZ点不导出，非有限强度按原有完整地图规则置0。

例如处理输出为`/home/gzq/voxel_slam_ws/maps/mutifastliosam_sc_map/processed_cleaned_scans`时，定位参数应指向它里面的**地图包目录**，不能只指向`scans/`或单个PCD：

```bash
source /home/gzq/voxel_slam_ws/install/setup.bash
ros2 launch voxel_slam vxlm_localization_rslidar.launch.py \
  map_path:=/home/gzq/voxel_slam_ws/maps/mutifastliosam_sc_map/processed_cleaned_scans/cleaned_scan_map \
  map_cloud_path:=/home/gzq/voxel_slam_ws/maps/mutifastliosam_sc_map/processed_cleaned_scans/map_full.pcd \
  use_sim_time:=true rviz:=true
```

`map_cloud_path`仍是仅供显示的合成PCD，需要另外显式指定，因为该launch默认会在`map_path/processed/map_full.pcd`寻找显示地图；它不决定匹配所用逐帧扫描。上述命令只示范地图选择，激光/IMU话题、外参、IMU单位等仍须与实际数据的定位配置匹配。启动后SC历史描述子由新地图的清理帧建立；这不保证定位精度一定提高，需独立测试。

如希望处理目录与原地图平级，直接设置绝对`output_dir`即可；地图包始终位于其`cleaned_scan_map/`子目录。原输入目录不会被覆盖。已有结果默认拒绝覆盖；`--overwrite`只允许替换带本工具生成标记且仅含规定文件的逐帧包，遇到额外用户文件、链接或非本工具地图则拒绝替换。与原有输出一致，覆盖运行时关闭某输出会移除该输出的旧版本，请按需先另设output_dir。

## 速腾配置切换（2026-11-18调参）

默认配置已启用共享地面保护，并同时保存两个后端的参数；切换 `dynamic_removal.backend` 即可选择，另一后端的字段被忽略。
也可显式使用 `config/freedom_rslidar.yaml`（FreeDOM+本工具地面保护）或 `config/raycast_rslidar.yaml`（原逐帧射线、缓存、4线程）。两者均输出原四类地图，默认不导出逐帧包。

```bash
ros2 launch voxel_map_tools process_map.launch.py config:=/home/gzq/voxel_slam_ws/src/voxel_map_tools/config/freedom_rslidar.yaml
ros2 launch voxel_map_tools process_map.launch.py config:=/home/gzq/voxel_slam_ws/src/voxel_map_tools/config/raycast_rslidar.yaml
```

原算法的1秒时间桶、空闲桶比例、2秒跨度、占据时间邻域和射线横向容差，在FreeDOM中没有完全等价参数；计数阈值不能直接按数字照搬。

## 三种方案的运行入口

三种方案共用 `process_map.launch.py`，通过 `config:=` 选择：

| 配置 | 动态后端 | 地面保护 | mutifastliosam输出子目录 |
|---|---|---|---|
| `raycast_rslidar.yaml` | 原raycast | 开 | `processed_raycast/` |
| `freedom_rslidar.yaml` | FreeDOM | 开 | `processed_freedom_ground_protection/` |
| `freedom_rslidar_no_ground_protection.yaml` | FreeDOM | 关 | `processed_freedom_no_ground_protection/` |

三个输入都是 `maps/mutifastliosam_sc_map`，后续地面拟合、去地面、障碍筛选及输出采样一致。
关闭地面保护仅影响动态删除时是否恢复可靠地面点，不会关闭后续地面拟合或去地面。
均保存完整/去地面/障碍PCD、PGM/YAML及统计配置，不额外导出逐帧包。
不播放bag。默认拒绝覆盖，确认重复生成同方案时加 `overwrite:=true`。

## 独立的动态地面保护高度

`dynamic_removal.ground_protection_height_m` 只控制动态候选删点时的可靠地面保护带。
`ground.free_height_m` 控制后续空闲观测的高度带；`ground.remove_height_m` 控制去地面阈值。
历史YAML未写新字段时，保护高度仍回退到free_height_m，保持原结果。
当前默认显式设置保护0.10m；`config/raycast_rslidar_ground008.yaml`用于只改变保护到0.08m的原方案实验，障碍范围保持0.10–1.50m，空闲高度仍0.10m。

### FreeDOM 保守邻域配置

```yaml
dynamic_removal:
  freedom:
    conservative_connectivity: 26 # 0、6、18、26；0表示仅自身，默认26。
```

旧配置省略此项时仍使用26。0模式仍要求当前体素满足`counts_to_free`，不跳过命中冲突或占据恢复判定；它清空FreeDOM的保守邻居集合，因此同时取消使用该集合的保守邻域传播及邻居恢复，不改变当前体素自身的判定，也不改变124邻域的激进传播配置。6/18/26采用相应保守邻居集合。此项不是简单保证“数字越小删得越多”，最终效果须实测。生效值保存在`resolved_config.yaml`和动态过滤统计中。

仅在本工具的YAML中填写该参数即可；FreeDOM独立ROS节点的参数接口本次不扩展。0模式为本地新增实验选项，不属于上游默认结果。

FreeDOM 的时序残留复核分支已移除。旧实验配置若含 `freedom_temporal_refinement`、`temporal_static_min_bins`、`temporal_static_min_span_sec`，需删除这三个字段后再运行；程序会明确拒绝这些旧字段，避免静默改变实验含义。历史实验配置与结果继续保留，原 `backend: raycast` 后端及其时间桶参数仍可使用。


### 地面建模消融模式

`ground.mode` 默认为 `global_partitioned`，保持原有跨窗口聚合与全程轨迹确认流程。
`window_partitioned` 在各窗口内分区拟合，仅使用该窗口上下文的轨迹和四邻接确认；
`window_single` 对整个窗口执行低点/完整点集两遍约束拟合，选一个有效平面，使用同样的轨迹高度检查。
单平面按有内点支持的网格建立查询索引，不在各网格重新拟合；各网格仍需至少3个内点。
后两种模式不共享跨窗口候选，各扫描由所属核心块的模型保护及分类，重叠仅作为上下文。
三种模式均保留坡度、支持数/比例、轨迹种子和有效观测范围约束，原有动态算法不变。
实验统计中的 `ground_model_coverage` 是分类点获得地面模型的比例，并非地面准确率；
`terrain_model_cells` 为至少出现过一次已确认模型的不同XY网格数，窗口模式另报 `window_model_instances`。
FreeDOM 后端额外记录原始动态候选数及逐扫描掩码的FNV-1a校验值，可核对不同消融中动态输入是否一致。
