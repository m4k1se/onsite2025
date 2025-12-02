# 全局路径规划功能指南

## 功能概述

`GlobalPathPlanner`类提供了在高精地图上进行全局路径规划的功能：

- **输入**: 起点和终点的经纬度坐标
- **算法**: Dijkstra最短路径算法
- **输出**: 规划的车道序列和路径中心线
- **可视化**: 在地图上绘制规划路径，支持经纬度和UTM两种坐标显示

## 快速开始

### 方法1: 使用示例脚本

**PowerShell**:
```powershell
.\simulation\example_path_planning.ps1
```

**批处理文件**:
```bash
simulation\example_path_planning.bat
```

**Python脚本**:
```bash
python simulation/example_path_planning.py
```

### 方法2: Python代码调用

```python
from simulation.utils.map_loader import MapLoader
from simulation.utils.path_planner import GlobalPathPlanner

# 1. 加载地图
map_loader = MapLoader(
    map_pkl_path='data/all_map_data_dict_tongji.pkl',
    zone_num=51
)

# 2. 创建规划器
planner = GlobalPathPlanner(map_loader)

# 3. 规划路径
result = planner.plan_path(
    start_lon=121.209907,  # 起点经度
    start_lat=31.292711,   # 起点纬度
    end_lon=121.209377,    # 终点经度
    end_lat=31.292517,     # 终点纬度
    verbose=True           # 输出详细信息
)

# 4. 检查结果
if result and result['success']:
    print(f"Path planning successful!")
    print(f"Path length: {result['path_length']:.1f} m")
    print(f"Number of lanes: {result['num_lanes']}")
    print(f"Lane sequence: {result['lane_path']}")

    # 5. 可视化
    planner.visualize_path(
        save_path='my_planned_path.png',
        show=False,
        use_latlon=True
    )
else:
    print("Path planning failed!")
```

## 核心类和方法

### GlobalPathPlanner类

#### 初始化

```python
planner = GlobalPathPlanner(map_loader)
```

**参数**:
- `map_loader`: MapLoader对象

#### plan_path()方法

```python
result = planner.plan_path(
    start_lon,    # 起点经度（度）
    start_lat,    # 起点纬度（度）
    end_lon,      # 终点经度（度）
    end_lat,      # 终点纬度（度）
    verbose=True  # 是否输出详细信息
)
```

**返回值** (dict):
```python
{
    'success': True,               # 是否成功
    'start_lon': 121.209907,       # 起点经度
    'start_lat': 31.292711,        # 起点纬度
    'end_lon': 121.209377,         # 终点经度
    'end_lat': 31.292517,          # 终点纬度
    'start_x': 329618.24,          # 起点UTM X坐标
    'start_y': 3463425.15,         # 起点UTM Y坐标
    'end_x': 329567.44,            # 终点UTM X坐标
    'end_y': 3463404.47,           # 终点UTM Y坐标
    'start_lane_id': '8.0.-2.-1',  # 起点车道ID
    'end_lane_id': '10.0.-1.-1',   # 终点车道ID
    'lane_path': [...],            # 车道ID序列
    'path_centerline': array(...), # 路径中心线坐标 (N,2)
    'path_length': 512.57,         # 路径总长度（米）
    'num_lanes': 16,               # 途经车道数
    'num_points': 1044             # 路径点数
}
```

#### visualize_path()方法

```python
fig, ax = planner.visualize_path(
    save_path='path.png',  # 保存路径
    show=False,            # 是否显示
    figsize=(16, 16),      # 图片大小
    use_latlon=True        # 是否使用经纬度坐标
)
```

**可视化元素**:
- 灰色背景：所有地图车道
- 蓝色粗线：规划的路径车道（高亮）
- 蓝色细线：连续的路径中心线
- 绿色圆圈：起点标记
- 红色方块：终点标记
- 蓝色箭头：行驶方向指示

## 使用场景

### 场景1: 基本路径规划

```python
# 规划从A点到B点的路径
result = planner.plan_path(
    start_lon=121.209907, start_lat=31.292711,
    end_lon=121.209377, end_lat=31.292517
)

# 可视化（经纬度坐标）
planner.visualize_path(
    save_path='path_latlon.png',
    use_latlon=True
)
```

### 场景2: 比较不同坐标系显示

```python
# 规划路径
planner.plan_path(start_lon, start_lat, end_lon, end_lat)

# 经纬度坐标显示
planner.visualize_path(
    save_path='path_latlon.png',
    use_latlon=True
)

# UTM坐标显示
planner.visualize_path(
    save_path='path_utm.png',
    use_latlon=False
)
```

### 场景3: 批量路径规划

```python
# 多组起点终点
waypoints = [
    (121.209907, 31.292711, 121.209377, 31.292517),
    (121.210000, 31.292800, 121.209500, 31.292600),
    # ... 更多点
]

results = []
for i, (slon, slat, elon, elat) in enumerate(waypoints):
    result = planner.plan_path(slon, slat, elon, elat, verbose=False)
    if result and result['success']:
        planner.visualize_path(
            save_path=f'path_{i+1}.png',
            show=False
        )
        results.append(result)

# 统计
total_length = sum(r['path_length'] for r in results)
print(f"Total planned length: {total_length:.1f} m")
```

### 场景4: 与仿真集成

```python
from simulation.scenarios.map_based_scenario import MapBasedScenario

# 先规划路径
planner = GlobalPathPlanner(map_loader)
result = planner.plan_path(start_lon, start_lat, end_lon, end_lat)

# 使用规划结果创建场景
if result['success']:
    scenario = MapBasedScenario(
        map_loader=map_loader,
        start_lon=result['start_lon'],
        start_lat=result['start_lat'],
        end_lon=result['end_lon'],
        end_lat=result['end_lat'],
        reference_speed=10.0
    )

    # 运行仿真...
```

## 路径规划算法

### Dijkstra算法

路径规划使用经典的Dijkstra最短路径算法：

1. **图构建**:
   - 节点：每条车道
   - 边：车道的successor连接关系
   - 权重：车道长度

2. **搜索过程**:
   - 从起点车道开始
   - 探索所有可达车道
   - 选择累积权重最小的路径
   - 到达终点车道

3. **复杂度**:
   - 时间复杂度：O((V+E)logV)，其中V=车道数，E=连接数
   - 空间复杂度：O(V)
   - 对于同济大学地图：V=1055，E=1110，约0.1秒

### 车道匹配

使用KDTree进行快速最近邻搜索：

```python
# 1. 将经纬度转换为UTM坐标
start_x, start_y = convert_point_to_utm(start_lon, start_lat, zone_num)

# 2. KDTree查找最近车道
distances, lane_ids = map_loader.find_nearest_lane([start_x, start_y], k=1)

# 3. 使用找到的车道作为起点/终点
start_lane_id = lane_ids[0]
```

## 输出文件

运行`example_path_planning.py`会生成以下文件：

1. **path_planning_example1.png**
   - 连通路径测试（经纬度坐标）
   - 完整的可视化，包含方向箭头

2. **path_planning_example2_utm.png**
   - 相同路径，使用UTM坐标显示
   - 适合需要米制距离的场景

3. **path_planning_example3_latlon.png**
   - 自定义路径（经纬度坐标）
   - 用户可修改坐标

4. **path_planning_example3_utm.png**
   - 自定义路径（UTM坐标）

## 常见问题

### Q1: 为什么找不到路径？

**A**: 可能原因：
1. 起点和终点的车道在图中不连通
2. 选择的点不在车道网络覆盖范围内
3. 车道连接关系不完整

**解决方法**:
```python
# 检查车道是否在图中
import networkx as nx

G = nx.DiGraph()
# ... 构建图 ...

start_lane_id = '8.0.-2.-1'
end_lane_id = '10.0.-1.-1'

print(f"Start lane in graph: {start_lane_id in G}")
print(f"End lane in graph: {end_lane_id in G}")

# 检查是否有路径
try:
    path = nx.shortest_path(G, start_lane_id, end_lane_id)
    print(f"Path exists: {len(path)} lanes")
except nx.NetworkXNoPath:
    print("No path found!")
```

### Q2: 如何选择合适的起点终点？

**A**: 建议方法：
1. 使用地图可视化工具先查看地图
2. 在车道密集区域选择点
3. 避免选择地图边缘的点
4. 可以使用现有示例中的坐标作为参考

### Q3: 路径规划很慢怎么办？

**A**: 优化建议：
1. 路径规划本身很快（<0.1秒）
2. 可视化可能较慢（特别是1055条车道的背景绘制）
3. 可以选择性绘制部分车道：
   ```python
   # 只绘制路径附近的车道
   planner.visualize_path(...)
   # 或关闭背景绘制（需修改代码）
   ```

### Q4: 如何获取路径的详细信息？

**A**: 访问结果字典：
```python
result = planner.plan_path(...)

# 车道序列
print(f"Lanes: {result['lane_path']}")

# 路径点坐标
path_points = result['path_centerline']
print(f"First point: {path_points[0]}")
print(f"Last point: {path_points[-1]}")

# 计算转弯角度
yaws = []
for i in range(len(path_points) - 1):
    dx = path_points[i+1, 0] - path_points[i, 0]
    dy = path_points[i+1, 1] - path_points[i, 1]
    yaw = np.arctan2(dy, dx)
    yaws.append(yaw)
```

### Q5: 可以规划多条路径吗？

**A**: 可以使用NetworkX的其他算法：
```python
import networkx as nx

# 获取所有简单路径（限制长度）
all_paths = list(nx.all_simple_paths(
    G, start_lane_id, end_lane_id, cutoff=20
))

print(f"Found {len(all_paths)} alternative paths")

# 计算每条路径的长度
for path in all_paths:
    length = sum(G[path[i]][path[i+1]]['weight']
                 for i in range(len(path)-1))
    print(f"Path length: {length:.1f} m")
```

## 技术细节

### 坐标系统

路径规划涉及三个坐标系统：

1. **WGS84（输入）**: 经纬度（度）
   - 用户指定的起点终点
   - 例如：(121.209907, 31.292711)

2. **UTM（计算）**: 平面坐标（米）
   - 路径规划内部使用
   - 例如：(329618.24, 3463425.15)

3. **显示坐标**: 可选经纬度或UTM
   - 可视化时的坐标轴显示

### 数据结构

**车道图**:
```python
G = nx.DiGraph()
G.add_node('8.0.-2.-1')
G.add_edge('8.0.-2.-1', '506.0.-2.-1', weight=32.5)
```

**路径中心线**:
```python
path_centerline: np.ndarray  # shape: (N, 2)
# [[x1, y1],
#  [x2, y2],
#  ...
#  [xN, yN]]
```

## 性能基准

基于同济大学地图（1055条车道，1110条连接）：

| 操作 | 时间 | 说明 |
|------|------|------|
| 地图加载 | ~0.5s | 加载pkl文件并构建KDTree |
| 车道匹配 | <0.001s | KDTree最近邻查询 |
| 路径规划 | ~0.1s | Dijkstra算法 |
| 路径中心线生成 | ~0.01s | 合并车道点 |
| 可视化 | ~5-10s | 绘制1055条车道+路径 |

## 扩展功能

### 自定义权重

```python
# 修改权重计算（例如考虑曲率）
for lane_id, lane_info in map_loader.lanes_info.items():
    length = lane_info.get('length', 10.0)
    curvature = lane_info.get('curvature', 0.0)
    weight = length * (1 + abs(curvature) * 10)  # 惩罚弯道
    # 添加边时使用新权重
```

### 添加约束

```python
# 避开某些车道
forbidden_lanes = ['8.0.-3.-1', '9.0.-3.-1']
G_filtered = G.copy()
G_filtered.remove_nodes_from(forbidden_lanes)
path = nx.shortest_path(G_filtered, start_lane_id, end_lane_id)
```

### 多目标优化

```python
# 考虑多个目标（长度、时间、舒适性）
def multi_objective_weight(lane_info):
    length = lane_info['length']
    curvature = abs(lane_info.get('curvature', 0))
    # 加权组合
    return 0.5 * length + 0.3 * curvature * 100 + ...
```

## 相关文件

- **核心实现**: `simulation/utils/path_planner.py`
- **示例脚本**: `simulation/example_path_planning.py`
- **批处理文件**: `simulation/example_path_planning.bat`
- **PowerShell脚本**: `simulation/example_path_planning.ps1`
- **地图加载器**: `simulation/utils/map_loader.py`
- **坐标转换**: `simulation/utils/coord_utils.py`

## 版本信息

- **功能版本**: v1.2.0
- **依赖**: networkx >= 2.0, numpy, matplotlib, pyproj

---

**提示**: 路径规划是自动驾驶仿真的第一步，规划好的路径可以直接用于创建MapBasedScenario并进行轨迹跟踪仿真。
