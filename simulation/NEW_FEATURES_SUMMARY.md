# 新功能总结

本文档总结了为自动驾驶仿真系统添加的新功能。

## 功能1: 地图可视化（显示经纬度坐标）

### 功能描述
在地图可视化时，坐标轴显示经纬度（度）而非UTM米制坐标，方便用户直观理解地理位置。

### 新增内容

**核心代码**:
- `simulation/utils/map_loader.py`: 添加了`visualize_map_with_latlon()`方法

**示例脚本**:
- `simulation/example_visualize_map_latlon.py` - Python示例
- `simulation/example_visualize_map_latlon.bat` - Windows批处理
- `simulation/example_visualize_map_latlon.ps1` - PowerShell脚本

**文档**:
- `simulation/MAP_VISUALIZATION_GUIDE.md` - 详细使用指南

### 快速使用

```bash
# PowerShell
.\simulation\example_visualize_map_latlon.ps1

# 或Python
python simulation/example_visualize_map_latlon.py
```

```python
from simulation.utils.map_loader import MapLoader

map_loader = MapLoader('data/all_map_data_dict_tongji.pkl', zone_num=51)

# 可视化地图（显示经纬度）
fig, ax = map_loader.visualize_map_with_latlon(
    color='steelblue',
    save_path='map_latlon.png'
)
```

### 技术特点
- 自动UTM→经纬度坐标转换
- 坐标轴刻度显示精度：5位小数（约1米）
- 支持全图或部分车道绘制
- 自动布局优化，避免标签重叠

---

## 功能2: 全局路径规划

### 功能描述
指定起点和终点的经纬度坐标，在高精地图上自动规划最优路径，并进行可视化展示。

### 新增内容

**核心代码**:
- `simulation/utils/path_planner.py`: 新增`GlobalPathPlanner`类
  - `plan_path()`: 执行路径规划
  - `visualize_path()`: 可视化规划结果

**示例脚本**:
- `simulation/example_path_planning.py` - Python示例
- `simulation/example_path_planning.bat` - Windows批处理
- `simulation/example_path_planning.ps1` - PowerShell脚本

**文档**:
- `simulation/PATH_PLANNING_GUIDE.md` - 详细使用指南

### 快速使用

```bash
# PowerShell
.\simulation\example_path_planning.ps1

# 或Python
python simulation/example_path_planning.py
```

```python
from simulation.utils.map_loader import MapLoader
from simulation.utils.path_planner import GlobalPathPlanner

# 加载地图
map_loader = MapLoader('data/all_map_data_dict_tongji.pkl', zone_num=51)

# 创建规划器
planner = GlobalPathPlanner(map_loader)

# 规划路径
result = planner.plan_path(
    start_lon=121.209907,
    start_lat=31.292711,
    end_lon=121.209377,
    end_lat=31.292517,
    verbose=True
)

# 可视化
if result['success']:
    planner.visualize_path(
        save_path='planned_path.png',
        use_latlon=True
    )
    print(f"Path length: {result['path_length']:.1f}m")
    print(f"Number of lanes: {result['num_lanes']}")
```

### 技术特点
- **算法**: Dijkstra最短路径算法
- **权重**: 车道长度
- **车道匹配**: KDTree快速最近邻搜索
- **输出**: 车道序列 + 路径中心线坐标
- **可视化元素**:
  - 灰色背景：所有地图车道
  - 蓝色高亮：规划的路径车道
  - 绿色圆圈：起点标记
  - 红色方块：终点标记
  - 蓝色箭头：行驶方向

### 规划结果示例

```python
{
    'success': True,
    'start_lon': 121.209907,
    'start_lat': 31.292711,
    'end_lon': 121.209377,
    'end_lat': 31.292517,
    'start_lane_id': '8.0.-2.-1',
    'end_lane_id': '10.0.-1.-1',
    'lane_path': ['8.0.-2.-1', '506.0.-2.-1', ...],  # 16条车道
    'path_centerline': array([[x1,y1], [x2,y2], ...]),  # 1044个点
    'path_length': 512.57,  # 米
    'num_lanes': 16,
    'num_points': 1044
}
```

### 性能

基于同济大学地图（1055条车道，1110条连接）：
- 车道匹配：<0.001秒
- 路径规划：~0.1秒
- 可视化：~5-10秒

---

## 重要Bug修复

### Bug: MapLoader.find_nearest_lane()返回截断的车道ID

**问题**: 当k=1时，返回的车道ID被截断（如'8.0.-1.-1'变成'8'）

**原因**: numpy数组索引和字符串处理问题

**修复** (`simulation/utils/map_loader.py:112-133`):
```python
def find_nearest_lane(self, position, k=1):
    distances, indices = self.kdtree.query(position, k=k)

    # 处理k=1的情况，确保返回数组
    if k == 1:
        distances = np.array([distances])
        indices = np.array([indices])

    # 获取车道ID（转换为Python字符串列表避免numpy截断）
    lane_ids = [str(self.lane_indices[idx]) for idx in indices]

    return distances, lane_ids
```

**影响**:
- 修复前：路径规划失败（车道ID不在图中）
- 修复后：正常工作

---

## 文档更新

### README.md

添加了两个新示例：
- **示例4**: 地图可视化（显示经纬度）
- **示例5**: 全局路径规划

### 新增指南文档

1. **MAP_VISUALIZATION_GUIDE.md**
   - 详细的地图可视化功能说明
   - 参数调整建议
   - 常见问题解答

2. **PATH_PLANNING_GUIDE.md**
   - 详细的路径规划功能说明
   - 算法原理
   - 多种使用场景
   - 性能基准
   - 扩展功能示例

---

## 所有新增文件清单

### Python核心代码
- `simulation/utils/path_planner.py` - 全局路径规划器类

### 示例脚本
- `simulation/example_visualize_map_latlon.py` - 地图可视化示例
- `simulation/example_visualize_map_latlon.bat` - Windows批处理
- `simulation/example_visualize_map_latlon.ps1` - PowerShell脚本
- `simulation/example_path_planning.py` - 路径规划示例
- `simulation/example_path_planning.bat` - Windows批处理
- `simulation/example_path_planning.ps1` - PowerShell脚本

### 文档
- `simulation/MAP_VISUALIZATION_GUIDE.md` - 地图可视化指南
- `simulation/PATH_PLANNING_GUIDE.md` - 路径规划指南
- `simulation/NEW_FEATURES_SUMMARY.md` - 本文档

---

## 使用建议

### 工作流程

**1. 查看地图**:
```bash
# 先查看整个地图，了解车道分布
python simulation/example_visualize_map_latlon.py
```

**2. 规划路径**:
```bash
# 指定起点终点，规划路径
python simulation/example_path_planning.py
```

**3. 运行仿真**:
```bash
# 使用规划的路径运行完整仿真
python simulation/main.py \
    --map_path data/all_map_data_dict_tongji.pkl \
    --zone_num 51 \
    --start_lon 121.209907 \
    --start_lat 31.292711 \
    --end_lon 121.209377 \
    --end_lat 31.292517 \
    --reference_speed 10.0 \
    --output_dir results/test1
```

### 与现有功能集成

**路径规划 + 仿真场景**:
```python
from simulation.utils.map_loader import MapLoader
from simulation.utils.path_planner import GlobalPathPlanner
from simulation.scenarios.map_based_scenario import MapBasedScenario

# 1. 规划路径
map_loader = MapLoader('data/all_map_data_dict_tongji.pkl', zone_num=51)
planner = GlobalPathPlanner(map_loader)
result = planner.plan_path(start_lon, start_lat, end_lon, end_lat)

# 2. 创建场景
scenario = MapBasedScenario(
    map_loader=map_loader,
    start_lon=result['start_lon'],
    start_lat=result['start_lat'],
    end_lon=result['end_lon'],
    end_lat=result['end_lat'],
    reference_speed=10.0
)

# 3. 运行仿真
# ... (使用BaseSimulator)
```

---

## 兼容性

所有新功能与现有系统完全兼容：
- ✅ 不影响现有的仿真流程
- ✅ 可以独立使用
- ✅ 可以与仿真系统集成
- ✅ 支持Windows PowerShell和命令提示符

---

## 依赖要求

新功能需要以下依赖（与现有系统一致）：
```bash
pip install numpy scipy matplotlib networkx pyproj
```

---

## 版本历史

- **v1.2.0** (2025-01-XX)
  - 添加全局路径规划功能
  - 添加地图经纬度可视化功能
  - 修复MapLoader车道ID截断问题
  - 添加详细的使用指南文档

- **v1.1.0** (2025-01-XX)
  - 完整的仿真框架
  - 基于地图的场景支持
  - 性能指标计算系统

---

## 反馈与支持

如有问题或建议，请：
1. 查阅相关指南文档
2. 运行示例脚本进行测试
3. 提交Issue或联系开发团队

---

**祝使用愉快！** 🚗💨
