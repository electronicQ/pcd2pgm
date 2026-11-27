# FreeDOM离线接口与Humble兼容补丁

本工具链接`freedom::freedom_core`，上游原始源码尚不提供此CMake导出接口，因此需要先应用本目录补丁。

- 上游：<https://github.com/LC-Robotics/FreeDOM>
- 基准分支：`ros2-jazzy`
- 精确基准提交：`d7a944cba19dc2fb2825e38bb7828301b1c16f83`
- 许可：MIT，原文见`FreeDOM_LICENSE`。

补丁包含共享核心库导出、Humble头文件兼容、ROS节点订阅/执行器适配、可配置launch，以及离线状态查询所需接口。未包含数据集、生成地图或本地构建产物。

在新工作空间中（假定本仓库位于`src/voxel_map_tools`）：

```bash
cd /path/to/workspace/src
git clone --branch ros2-jazzy https://github.com/LC-Robotics/FreeDOM.git
git -C FreeDOM checkout d7a944cba19dc2fb2825e38bb7828301b1c16f83
git -C FreeDOM apply --check ../voxel_map_tools/third_party/patches/freedom_ros2_humble_core.patch
git -C FreeDOM apply ../voxel_map_tools/third_party/patches/freedom_ros2_humble_core.patch
cd ..
source /opt/ros/humble/setup.bash
colcon build --packages-up-to voxel_map_tools --symlink-install
```

补丁只应用一次；现有工作空间已经包含这些修改时不要重复应用。更新上游后须重新核对接口和补丁适用性。
