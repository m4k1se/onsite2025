# 自动驾驶规划控制仿真系统

基于高精地图的自动驾驶规划控制算法仿真与验证系统。

## 功能特性

### ✓ 核心功能
- **高精地图支持**: 加载OpenDRIVE格式的高精地图(.pkl)
- **指定起点终点**: 通过经纬度坐标指定仿真起点和终点
- **自动路径规划**: 使用Dijkstra算法在车道网络中找到最短路径
- **IDM规划控制**: 集成原有的IDM+Stanley规划控制算法
- **实时仿真**: 高效的仿真循环，支持千倍以上实时率
- **完整可视化**: 在地图背景上展示轨迹、速度、控制量等
- **性能指标**: 自动计算跟踪精度、安全性、舒适性等指标

### 🎯 仿真评估指标

**1. 轨迹跟踪精度** (40分)
- 横向误差 RMS、最大值
- 航向误差 RMS、最大值
- 速度误差 RMS、最大值

**2. 安全性** (30分)
- 横向偏离检测
- 安全边界违规统计
- 超速违规检测
- 目标到达判断

**3. 舒适性** (20分)
- 纵向加速度统计
- 急动度(Jerk)计算
- 横向加速度统计
- 舒适性违规检测

**4. 规划合理性** (10分)
- 路径效率评估
- 平均速度统计
- 停止次数统计
- 控制平滑度评分

## 系统架构

```
simulation/
├── core/                    # 核心仿真模块
│   ├── vehicle_dynamics.py # 车辆运动学模型（单轨模型）
│   └── base_simulator.py   # 仿真器核心逻辑
├── scenarios/               # 场景模块
│   ├── base_scenario.py    # 场景基类
│   ├── straight_scenario.py# 直道场景
│   └── map_based_scenario.py# 基于地图的场景
├── utils/                   # 工具模块
│   ├── coord_utils.py      # 坐标转换（WGS84↔UTM）
│   ├── map_loader.py       # 地图加载器
│   ├── observation_builder.py # 观测数据构建器
│   ├── visualizer.py       # 可视化工具
│   └── metrics_calculator.py # 指标计算器
├── main.py                 # 主程序入口
└── README.md              # 本文档
```

## 快速开始

### 1. 环境要求

- Python 3.9+
- 必需依赖:
  ```bash
  pip install numpy scipy matplotlib networkx pyproj
  ```

### 2. 基本使用

#### 方法1: 命令行运行

```bash
python simulation/main.py \
    --map_path data/all_map_data_dict_tongji.pkl \
    --zone_num 51 \
    --start_lon 121.500 \
    --start_lat 31.290 \
    --end_lon 121.502 \
    --end_lat 31.292 \
    --reference_speed 10.0 \
    --output_dir results/test1
```

**Windows用户**: 直接运行 `example_run.bat`

#### 方法2: Python脚本调用

```python
from simulation.utils.map_loader import MapLoader
from simulation.scenarios.map_based_scenario import MapBasedScenario
from simulation.core.base_simulator import BaseSimulator
from simulation.utils.observation_builder import ObservationBuilder
from planner.IDM.idm import IDM

# 1. 加载地图
map_loader = MapLoader('data/all_map_data_dict_tongji.pkl', zone_num=51)

# 2. 创建场景
scenario = MapBasedScenario(
    map_loader=map_loader,
    start_lon=121.500, start_lat=31.290,
    end_lon=121.502, end_lat=31.292,
    reference_speed=10.0
)

# 3. 创建规划器和仿真器
planner = IDM(zone_num=51)
obs_builder = ObservationBuilder(dt=0.05)
simulator = BaseSimulator(dt=0.05)

# 4. 运行仿真
simulator.reset(scenario, planner, obs_builder)
result = simulator.run(verbose=True)

# 5. 查看结果
print(f"成功: {result['success']}")
print(f"总时间: {result['total_time']:.2f}s")
```

### 3. 命令行参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `--map_path` | str | data/all_map_data_dict_tongji.pkl | 地图文件路径 |
| `--zone_num` | int | 51 | UTM区域编号（上海=51, 北京=50） |
| `--start_lon` | float | 必需 | 起点经度 |
| `--start_lat` | float | 必需 | 起点纬度 |
| `--end_lon` | float | 必需 | 终点经度 |
| `--end_lat` | float | 必需 | 终点纬度 |
| `--reference_speed` | float | 10.0 | 参考速度 (m/s) |
| `--dt` | float | 0.05 | 仿真时间步长 (s) |
| `--max_steps` | int | 10000 | 最大仿真步数 |
| `--output_dir` | str | results | 结果输出目录 |
| `--save_trajectory` | flag | False | 保存轨迹数据到npy文件 |

## 输出结果

仿真完成后，会在输出目录生成以下文件：

1. **simulation_result.png**: 完整仿真结果（6子图）
   - 轨迹对比
   - 速度曲线
   - 横向误差
   - 航向误差
   - 加速度
   - 转角

2. **trajectory.png**: 轨迹大图（带车辆姿态）

3. **map_with_trajectory.png**: 地图背景上的轨迹

4. **metrics.txt**: 性能指标报告

5. **trajectory_data.npy**: 轨迹数据（可选）

## 使用示例

### 示例1: 同济大学地图仿真

```bash
# 短距离测试
python simulation/main.py \
    --map_path data/all_map_data_dict_tongji.pkl \
    --zone_num 51 \
    --start_lon 121.500 --start_lat 31.290 \
    --end_lon 121.501 --end_lat 31.291 \
    --reference_speed 8.0
```

### 示例2: 直道场景测试

```python
from simulation.scenarios.straight_scenario import StraightScenario

# 创建100米直道
scenario = StraightScenario(
    start_x=0, start_y=0,
    length=100.0,
    heading=0.0,
    reference_speed=10.0
)
```

### 示例3: 带偏移的场景

```python
from simulation.scenarios.straight_scenario import OffsetStraightScenario

# 横向偏离3米的起点
scenario = OffsetStraightScenario(
    start_x=0, start_y=0,
    length=150.0,
    lateral_offset=3.0,  # 左偏3米
    yaw_offset=0.087,    # 偏5度
    reference_speed=12.0
)
```

### 示例4: 地图可视化（显示经纬度）

```python
from simulation.utils.map_loader import MapLoader

# 加载地图
map_loader = MapLoader(
    map_pkl_path='data/all_map_data_dict_tongji.pkl',
    zone_num=51
)

# 可视化地图（坐标轴显示经纬度）
fig, ax = map_loader.visualize_map_with_latlon(
    color='steelblue',
    linewidth=0.8,
    alpha=0.6,
    figsize=(16, 16),
    save_path='map_latlon.png',
    show=False,
    title='High-Precision Map with Lat/Lon Coordinates'
)
```

**命令行快速运行**:
```bash
# Windows用户
example_visualize_map_latlon.bat

# 或直接运行Python脚本
python simulation/example_visualize_map_latlon.py
```

**输出说明**:
- 生成的地图坐标轴显示经纬度（度数）而非UTM米制坐标
- 横轴（X轴）: 经度 (Longitude)
- 纵轴（Y轴）: 纬度 (Latitude)
- 适合需要直观查看地理位置的场景

### 示例5: 全局路径规划

```python
from simulation.utils.map_loader import MapLoader
from simulation.utils.path_planner import GlobalPathPlanner

# 加载地图
map_loader = MapLoader(
    map_pkl_path='data/all_map_data_dict_tongji.pkl',
    zone_num=51
)

# 创建路径规划器
planner = GlobalPathPlanner(map_loader)

# 规划路径（指定起点终点经纬度）
result = planner.plan_path(
    start_lon=121.209907,
    start_lat=31.292711,
    end_lon=121.209377,
    end_lat=31.292517,
    verbose=True
)

# 可视化路径
if result and result['success']:
    planner.visualize_path(
        save_path='planned_path.png',
        show=False,
        use_latlon=True  # 使用经纬度坐标
    )
    print(f"Path length: {result['path_length']:.1f}m")
    print(f"Number of lanes: {result['num_lanes']}")
```

**命令行快速运行**:
```bash
# Windows用户（PowerShell）
.\simulation\example_path_planning.ps1

# 或使用批处理文件
simulation\example_path_planning.bat

# 或直接运行Python脚本
python simulation/example_path_planning.py
```

**输出说明**:
- 自动在车道网络中寻找最短路径（Dijkstra算法）
- 生成包含以下元素的可视化图：
  - 灰色背景：所有地图车道
  - 蓝色高亮：规划的路径车道
  - 绿色圆圈：起点
  - 红色方块：终点
  - 蓝色箭头：行驶方向
- 支持经纬度和UTM两种坐标显示模式

**路径规划特点**:
- 基于车道连接关系的图搜索
- 考虑车道长度作为权重
- 自动处理车道切换和连接
- 实时输出规划过程和结果

## 性能指标解读

### 综合评分等级
- **A级** (90-100分): 优秀，所有指标表现出色
- **B级** (80-89分): 良好，大部分指标达标
- **C级** (70-79分): 合格，基本满足要求
- **D级** (60-69分): 及格，部分指标需改进
- **F级** (<60分): 不合格，多项指标不达标

### 典型指标参考值

| 指标 | 优秀 | 良好 | 合格 | 需改进 |
|------|------|------|------|--------|
| 横向误差 RMS | <0.1m | 0.1-0.3m | 0.3-0.5m | >0.5m |
| 航向误差 RMS | <2° | 2-5° | 5-8° | >8° |
| 加速度 RMS | <1.5m/s² | 1.5-2.0m/s² | 2.0-2.5m/s² | >2.5m/s² |
| 路径效率 | >0.95 | 0.90-0.95 | 0.85-0.90 | <0.85 |

## 常见问题

### Q1: 地图加载失败？
**A**: 检查地图文件路径是否正确，确保pkl文件存在且格式正确。

### Q2: 无法找到路径？
**A**: 可能起点终点之间没有连通的车道。尝试：
- 选择距离更近的起点终点
- 检查地图数据的车道连接关系
- 使用直道场景进行测试

### Q3: 仿真运行很慢？
**A**:
- 减小最大步数 `--max_steps`
- 增大时间步长 `--dt` (如0.1)
- 检查规划器算法的计算复杂度

### Q4: 可视化图片中文乱码？
**A**: 这是matplotlib字体问题，不影响功能。可以：
- 忽略warnings
- 或配置matplotlib使用中文字体

## 开发与扩展

### 添加新的场景类型

```python
from simulation.scenarios.base_scenario import BaseScenario

class MyCustomScenario(BaseScenario):
    def __init__(self, ...):
        super().__init__(name="CustomScenario")
        # 自定义初始化

    def generate_reference_trajectory(self):
        # 生成参考轨迹
        # 返回 (N, 4) numpy数组: [x, y, yaw, v_ref]
        return self.reference_trajectory
```

### 添加新的指标

```python
from simulation.utils.metrics_calculator import MetricsCalculator

class MyMetricsCalculator(MetricsCalculator):
    def calculate_custom_metric(self, data):
        # 自定义指标计算
        return metrics
```

## 技术细节

### 车辆运动学模型

使用单轨(bicycle)模型：

```
x' = v * cos(yaw)
y' = v * sin(yaw)
yaw' = v * tan(delta) / L
v' = a
```

- L = 3.0m (轴距)
- dt = 0.05s (20Hz)

### 坐标系统

- **WGS84**: 经纬度坐标系（输入）
- **UTM**: 平面坐标系（仿真计算）
- Zone 51: 上海地区
- Zone 50: 北京地区

### 规划控制算法

集成原有的IDM+Stanley算法：
- **IDM**: 智能驾驶模型（纵向控制）
- **Stanley**: 横向控制算法

## 版本历史

- **v1.0.0** (2025-01-XX)
  - 初始版本发布
  - 完整的仿真框架
  - 基于地图的场景支持
  - 性能指标计算系统
  - 可视化工具

## 许可证

本项目仅供研究和教育使用。

## 联系方式

如有问题或建议，请提Issue或联系开发团队。

---

**祝仿真顺利！** 🚗💨
