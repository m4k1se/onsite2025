# 地图可视化功能说明

## 功能概述

`MapLoader`类提供了两种地图可视化方法：

1. **`visualize_lanes(ax, ...)`** - 在已有的matplotlib轴上绘制车道（UTM坐标）
2. **`visualize_map_with_latlon(...)`** - 创建新图并显示经纬度坐标（新增功能）

## 新功能：显示经纬度坐标

### 方法签名

```python
def visualize_map_with_latlon(self,
                              lane_ids=None,
                              color='blue',
                              linewidth=0.8,
                              alpha=0.6,
                              figsize=(14, 14),
                              save_path=None,
                              show=False,
                              title='Map Visualization'):
    """
    可视化地图并显示经纬度坐标

    参数:
        lane_ids (list): 要绘制的车道ID列表，None表示绘制所有车道
        color (str): 车道线颜色
        linewidth (float): 线宽
        alpha (float): 透明度
        figsize (tuple): 图片大小
        save_path (str): 保存路径，None表示不保存
        show (bool): 是否显示图片
        title (str): 图片标题

    返回:
        tuple: (fig, ax) matplotlib图形和轴对象
    """
```

### 快速使用

#### 方法1: 使用示例脚本

**Windows用户**:
```bash
# 直接运行批处理文件
example_visualize_map_latlon.bat
```

**所有平台**:
```bash
python simulation/example_visualize_map_latlon.py
```

#### 方法2: Python代码调用

```python
from simulation.utils.map_loader import MapLoader

# 加载地图
map_loader = MapLoader(
    map_pkl_path='data/all_map_data_dict_tongji.pkl',
    zone_num=51
)

# 可视化整个地图
fig, ax = map_loader.visualize_map_with_latlon(
    save_path='map_with_latlon.png'
)

# 可视化部分车道
selected_lanes = map_loader.get_all_lane_ids()[:100]
fig, ax = map_loader.visualize_map_with_latlon(
    lane_ids=selected_lanes,
    color='darkorange',
    save_path='map_partial.png'
)
```

## 功能特点

### 1. 自动坐标转换

内部使用UTM坐标绘制，但坐标轴自动显示为经纬度：

- **横轴（X轴）**: 经度 (Longitude, 单位：度)
- **纵轴（Y轴）**: 纬度 (Latitude, 单位：度)

### 2. 刻度精度

经纬度显示精度为5位小数（约1米精度）：
- 示例：`121.50123`°（经度）
- 示例：`31.29045`°（纬度）

### 3. 自动布局优化

- 刻度标签自动旋转45度（避免重叠）
- 自动调整图形布局（`plt.tight_layout()`）
- 等比例坐标轴（`ax.axis('equal')`）

### 4. 灵活的输出选项

```python
# 仅保存文件
fig, ax = map_loader.visualize_map_with_latlon(
    save_path='output.png',
    show=False  # 不显示窗口
)

# 显示但不保存
fig, ax = map_loader.visualize_map_with_latlon(
    save_path=None,
    show=True  # 显示交互窗口
)

# 保存并显示
fig, ax = map_loader.visualize_map_with_latlon(
    save_path='output.png',
    show=True
)

# 获取图形对象后自定义
fig, ax = map_loader.visualize_map_with_latlon()
ax.plot([121.5, 121.51], [31.29, 31.30], 'ro-', label='Custom')
ax.legend()
fig.savefig('custom_map.png')
```

## 参数调整建议

### 颜色方案

```python
# 蓝色系（默认）
color='steelblue'

# 橙色系（高对比度）
color='darkorange'

# 绿色系（导航风格）
color='forestgreen'

# 灰色系（背景地图）
color='lightgray'
```

### 线宽和透明度

```python
# 细线，低透明度（大范围地图）
linewidth=0.5, alpha=0.4

# 标准（默认）
linewidth=0.8, alpha=0.6

# 粗线，高透明度（局部详细图）
linewidth=1.5, alpha=0.8
```

### 图片尺寸

```python
# 小图（快速预览）
figsize=(10, 10)

# 标准（默认）
figsize=(14, 14)

# 大图（高清打印）
figsize=(20, 20)
```

## 输出示例

运行`example_visualize_map_latlon.py`会生成：

1. **map_with_latlon_coordinates.png**
   - 完整地图（1055条车道）
   - 坐标轴显示经纬度
   - 适合查看整体地图布局

2. **map_partial_with_latlon.png**
   - 局部地图（前100条车道）
   - 更清晰的细节
   - 适合查看局部区域

## 技术细节

### 坐标转换原理

1. 地图数据以UTM坐标存储（单位：米）
2. 绘制时使用UTM坐标（保持精度和性能）
3. 使用`FuncFormatter`动态转换坐标轴刻度：
   ```python
   def utm_to_lon_formatter(x, pos):
       y_mid = (ylim[0] + ylim[1]) / 2
       lon, _ = convert_point_to_lonlat(x, y_mid, zone_num)
       return f'{lon:.5f}'
   ```

### 性能考虑

- 大规模地图（1000+车道）可能需要5-10秒渲染
- 建议使用`lane_ids`参数绘制局部区域以加速
- 坐标转换在刻度生成时执行，不影响绘制性能

## 常见问题

### Q1: 中文标题显示为方框？

**A**: 这是matplotlib字体问题，不影响功能。解决方法：
```python
# 使用英文标题（推荐）
title='High-Precision Map'

# 或配置中文字体（高级用户）
import matplotlib.pyplot as plt
plt.rcParams['font.sans-serif'] = ['SimHei']
```

### Q2: 坐标轴刻度不准确？

**A**: 坐标转换使用轴中点计算，对于大范围地图可能有微小偏差（<0.0001°）。这是正常的，不影响实际使用。

### Q3: 如何只显示特定区域？

**A**: 使用`lane_ids`参数：
```python
# 先找到目标区域的车道
target_x, target_y = 329600, 3463420  # UTM坐标
distances, lane_ids = map_loader.find_nearest_lane([target_x, target_y], k=50)

# 只绘制这些车道
fig, ax = map_loader.visualize_map_with_latlon(lane_ids=lane_ids)
```

### Q4: 能否同时显示UTM和经纬度？

**A**: 可以使用双轴：
```python
fig, ax1 = plt.subplots()
map_loader.visualize_lanes(ax1)  # UTM坐标
ax1.set_xlabel('UTM X (m)')
ax1.set_ylabel('UTM Y (m)')

# 创建第二轴显示经纬度（需要自定义实现）
```

## 相关文件

- **实现代码**: `simulation/utils/map_loader.py`
- **示例脚本**: `simulation/example_visualize_map_latlon.py`
- **批处理文件**: `simulation/example_visualize_map_latlon.bat`
- **坐标工具**: `simulation/utils/coord_utils.py`

## 版本信息

- **添加版本**: v1.1.0
- **依赖**: matplotlib >= 3.0, pyproj >= 2.0

---

**提示**: 该功能适合需要在地理坐标系下查看地图的场景，如与GPS数据对比、规划路线等。
