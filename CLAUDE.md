# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

这是一个基于 ROS 的自动驾驶规划控制算法仓库,实现了 IDM (Intelligent Driver Model) 跟驰模型及 Stanley 横向控制算法。系统通过 ROS 消息接收传感器数据(GPS、障碍物、红绿灯、故障车等),进行路径规划和轨迹跟踪,输出车辆控制指令(加速度、前轮转角、转向灯)。

## 核心架构

### 主要模块

1. **入口程序** (`main.py`):
   - 调用 `demo/start_main.py` 启动主循环

2. **主控制循环** (`demo/start_main.py`):
   - 50Hz 控制频率 (target_period = 0.05s)
   - 实时接收 ROS 消息并更新观测数据
   - 调用 IDM 规划器生成控制指令
   - 发布控制指令到 ROS

3. **ROS 消息接口** (`demo/RosMsg.py`):
   - 订阅话题:
     - `sensorgps`: 主车 GPS 数据
     - `/objectTrack/track_results8CornerForRviz`: 障碍物跟踪结果
     - `test_trajectory_req`: 全局轨迹任务点
     - `tftrafficlight`: 红绿灯信息
     - `staticobject`: 故障车和施工区
   - 发布话题:
     - `controlcmd`: 车辆控制指令 [加速度, 前轮转角, 挡位, 转向灯]

4. **规划器基类** (`planner/plannerBase.py`):
   - 定义抽象接口: `init()` 和 `act()`
   - 所有规划器必须继承此基类

5. **IDM 规划器** (`planner/IDM/idm.py`):
   - 继承 `PlannerBase`
   - `init()`: 根据途经点进行全局路径规划和局部路径规划
   - `act()`: 每帧执行,返回 [加速度, 前轮转角, 转向灯]
   - 核心功能:
     - 基于 OpenDrive 地图的全局/局部路径规划
     - Stanley 横向控制算法
     - IDM 纵向速度控制
     - 静态障碍物检测与动态避障重规划
     - 红绿灯停车控制
     - 曲率限制速度

6. **路径规划工具** (`planner/IDM/tools.py`):
   - 车道图构建: `build_lane_graph_from_dict()`
   - 全局路径规划: `global_planning()` (基于 Dijkstra)
   - 局部路径规划: `local_planning()` (五次多项式平滑)
   - 车道匹配: `find_nearest_lane()` (基于 KDTree)

7. **观测数据结构** (`utils/observation.py`):
   - `Observation`: 包含主车、障碍物、红绿灯、故障车信息
   - `EgoStatus`: 主车状态 (x, y, v, a, yaw, width, length)
   - `ObjectStatus`: 障碍物状态

8. **OpenDrive 地图解析** (`utils/opendrive2discretenet/`):
   - 解析 `.xodr` 文件
   - 提取车道中心线、连接关系、车道线类型/颜色
   - 生成离散化路网

## 配置文件 (`config.ini`)

### 地图设置
- `zone_num`: UTM 坐标区域编号 (北京 50, 上海 51)
- `pkl_path`: 预处理地图文件路径 (包含车道信息、路径点、连接关系)

### 纵向控制参数
- `max_speed`: 最高车速 (m/s)
- `max_a` / `min_a`: 加速度限制 (m/s²)
- `max_j`: 加加速度限制 (m/s³)
- `ka`: 速度控制比例系数

### 横向控制参数 (Stanley)
- `max_ay`: 最大横向加速度 (m/s²)
- `k_base`: Stanley 基础增益 (影响跟踪精度和稳定性)
- `k_yaw`: 参考航向增益
- `max_ey`: 横向误差饱和值 (m)
- `kfr`: 方向盘转角滤波系数 (0~1)

### 动态避障参数
- `obj_stop_v`: 障碍物静止判断阈值 (m/s)
- `t_static`: 触发避障的持续时间阈值 (s)
- `t_lock`: 死锁解除时间 (s)

## 关键数据结构

### 地图数据 (pkl 文件)
```python
all_data_dict = {
    'lane_id': {
        'center_vertices': [[lon, lat], ...],  # 车道中心线点
        'center_vertices_utm': [[x, y], ...],  # UTM 坐标
        'length': float,                        # 车道长度
        'left_lane': 'lane_id' or None,
        'right_lane': 'lane_id' or None,
        'connect': {
            'successor': ['lane_id', ...],
            'left': ['lane_id', ...],
            'right': ['lane_id', ...]
        },
        'left_type': int,   # 0=none, 1=broken, 2=broken broken, 3=solid, 4=solid solid
        'right_type': int,
        'left_color': int,  # 0=none, 1=white, 2=yellow
        'right_color': int
    }
}
```

### 轨迹任务点格式
```python
trajectory = [
    [lon, lat, course_angle, speed_limit, site_type],
    # site_type: 0=起点, 1=终点, 2=普通, 3=必经
]
```

## 算法流程

### 初始化阶段 (`init()`)
1. 加载预处理地图数据 (pkl 文件)
2. 构建车道有向图 (考虑车道线类型和颜色)
3. 构建车道 KDTree (加速最近邻查找)
4. 根据途经点序列进行全局路径规划 (Dijkstra)
5. 局部路径规划 (五次多项式平滑连接)
6. 前后扩展路径各 10 个点

### 控制循环 (`act()`)
1. 更新主车和障碍物观测数据 (UpdateObs)
2. 路径点匹配 (find_nearest_point)
3. 红绿灯停车控制 (traffic_stop)
4. 检测静态障碍物 (check_static)
5. 动态避障重规划 (re_planning_with_static)
   - 检测路径上的静态障碍物
   - 尝试左/右换道避障
   - 重新进行全局和局部路径规划
6. Stanley 横向控制 (stanley)
   - 计算横向误差和航向误差
   - 输出前轮转角
7. 纵向速度控制
   - 曲率限速 (curvature)
   - 障碍物避让 (obs_avoidance)
   - IDM 加速度计算
8. 滤波和限幅
   - 前轮转角滤波 (kfr)
   - 加速度限幅 (max_a, min_a)
   - 加加速度限制 (max_j)

## 坐标系统

- **输入**: WGS84 经纬度 (lon, lat)
- **内部计算**: UTM 投影坐标 (x, y) - 使用 pyproj
- **航向角**:
  - ROS 输入: 以东为 0°, 北为 90°
  - 内部计算: 以 x 轴正向为 0, 逆时针为正 (弧度制)
  - 转换公式: `yaw_rad = radians(90 - yaw_deg)`

## 开发注意事项

### 修改控制参数
- 修改 `config.ini` 中的参数,无需重启即可生效
- 横向控制调优: 增大 `k_base` 提高跟踪精度但可能导致震荡
- 纵向控制调优: 调整 `ka` 改变加速响应速度

### 添加新的规划器
1. 在 `planner/` 目录下创建新文件
2. 继承 `PlannerBase` 并实现 `init()` 和 `act()`
3. 在 `demo/start_main.py` 中替换 `IDM()` 为新规划器

### 地图数据更新
1. 准备 `.xodr` OpenDrive 格式地图文件
2. 使用 `utils/opendrive2discretenet/` 解析生成 pkl 文件
3. 更新 `config.ini` 中的 `pkl_path` 和 `zone_num`

### 调试工具
- 设置较大的 `max_ey` 允许更大横向误差以调试路径规划
- 设置较小的 `max_speed` 便于观察算法行为
- 检查 `static_list` 字典监控静态障碍物检测
- 查看 `route` 和 `route0` 对比原始和动态调整后的路径

### 性能优化
- 控制循环必须在 50ms 内完成 (20Hz)
- 超时会打印红色警告: "warning, loop timeout"
- 优化 KDTree 搜索范围 (find_nearest_point 中的 ±20 窗口)
- 避免频繁的全局重规划

### ROS 依赖
- 需要 `common_msgs` 和 `device_msgs` 包
- 主要消息类型: `sensorgps`, `controlcmd`, `sensorobjects`, `participantTrajectories`, `trafficlightlist`, `staticobjects`

### Python 版本
- 代码库支持 Python 3.5-3.12 (从 `__pycache__` 可见)
- 主要依赖: numpy, scipy, networkx, pyproj, rospy
