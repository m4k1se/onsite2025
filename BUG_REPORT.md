# 代码库 Bug 分析报告

**生成日期**: 2025-12-01
**分析范围**: 自动驾驶规划控制算法代码库
**发现 Bug 总数**: 18 个

---

## 📊 Bug 统计概览

| 严重程度 | 数量 | 影响 |
|---------|------|------|
| 🔴 严重 | 3 | 导致算法计算错误，可能引发安全问题 |
| 🟠 高 | 7 | 可能导致程序崩溃或核心功能失效 |
| 🟡 中 | 6 | 可能导致不正确行为，降低鲁棒性 |
| 🟢 低 | 2 | 代码质量问题，不影响功能 |

---

## 🔴 严重级别 Bug

### Bug #1: 障碍物速度计算公式错误 ⚠️ **最严重**

**文件**: `demo/start_main.py`
**行号**: 68
**严重程度**: 🔴 严重

**问题代码**:
```python
vxr = msg['vx']  # 相对速度x分量
vyr = msg['vy']  # 相对速度y分量
v_obs = abs(ego[3] - math.sqrt(vxr**2 + vyr**2))  # ❌ 错误的计算方式
```

**错误分析**:
1. `vxr` 和 `vyr` 是障碍物相对于主车的相对速度（向量）
2. `ego[3]` 是主车的速度标量（没有方向信息）
3. 将标量速度直接相减 `abs(ego_speed - obs_rel_speed)` 在物理上是错误的
4. 正确的做法应该是：
   - 方案A: 直接使用相对速度的模
   - 方案B: 通过向量合成计算障碍物的绝对速度

**正确代码**:
```python
# 方案A: 使用相对速度模（推荐，简单直接）
v_obs = math.sqrt(vxr**2 + vyr**2)

# 方案B: 计算绝对速度（需要主车速度向量）
# ego_vx = ego[6]  # speedE
# ego_vy = ego[7]  # speedN
# v_obs = math.sqrt((ego_vx + vxr)**2 + (ego_vy + vyr)**2)
```

**影响分析**:
- IDM 跟驰算法依赖准确的障碍物速度来计算安全距离和加速度
- 错误的速度会导致：
  - 误判障碍物速度，可能计算出过大或过小的加速度
  - 在跟车场景下可能刹车过猛或反应迟缓
  - **存在碰撞风险**
- 严重程度：⭐⭐⭐⭐⭐ (5/5)

---

### Bug #2: 静态障碍物航向角索引错误

**文件**: `planner/IDM/idm.py`
**行号**: 633
**严重程度**: 🔴 严重

**问题代码**:
```python
if self.static_list[key][3] > t_lock*20:
    yaw_obs = self.static_list[key][3]  # ❌ 错误：[3]是时刻数，不是航向角
```

**错误分析**:
根据第 618-620 行的代码，`static_list[key]` 的数据结构为：
```python
self.static_list[key] = [x, y, near_idx, 存在时刻数, yaw]
#                        [0] [1]  [2]      [3]         [4]
```
- 索引 [3] 存储的是"存在时刻数"（整数，表示障碍物出现的帧数）
- 索引 [4] 才是航向角 `yaw`

**正确代码**:
```python
if self.static_list[key][3] > t_lock*20:
    yaw_obs = self.static_list[key][4]  # ✓ 正确：使用索引[4]获取航向角
```

**影响分析**:
- 第 637 行的角度比较会使用错误的值：
  ```python
  if abs(yaw_ego - yaw_obs) % (2*math.pi) > math.radians(20):
  ```
- 会导致静态障碍物的朝向判断完全错误
- 可能错过需要避障的静态障碍物（如故障车、路障等）
- **存在碰撞风险**
- 严重程度：⭐⭐⭐⭐⭐ (5/5)

---

### Bug #3: 曲率计算时的变量混淆

**文件**: `planner/IDM/idm.py`
**行号**: 878
**严重程度**: 🔴 严重

**问题代码**:
```python
kappa_f = self.curvature(near_idx_f)  # 前轮位置的曲率
if near_idx_f > 0:
    kappa_f1 = self.curvature(near_idx_f - 1)
else:
    kappa_f1 = kappa_r  # ❌ 错误：应该用 kappa_f 而不是 kappa_r
```

**错误分析**:
- `kappa_r` 是后轮位置（`near_idx`）的曲率
- `kappa_f` 是前轮位置（`near_idx_f`）的曲率
- 当前轮索引 `near_idx_f == 0` 时，应该使用前轮当前位置的曲率 `kappa_f` 作为后备值
- 使用后轮曲率 `kappa_r` 是逻辑错误

**正确代码**:
```python
if near_idx_f > 0:
    kappa_f1 = self.curvature(near_idx_f - 1)
else:
    kappa_f1 = kappa_f  # ✓ 正确：使用前轮当前曲率
```

**影响分析**:
- 第 885 行计算最大转向速度时使用了这个值：
  ```python
  max_turn_speed = math.sqrt(ay_max / min([max([kappa_f, kappa_r, kappa_f1, ...]), 1]))
  ```
- 错误的曲率会导致最大速度计算不准确
- 可能导致：
  - 弯道超速（如果曲率被低估）
  - 不必要的过度减速（如果曲率被高估）
- 严重程度：⭐⭐⭐⭐ (4/5)

---

## 🟠 高级别 Bug

### Bug #4: 深拷贝缺失导致 20 秒超时检测失效

**文件**: `demo/start_main.py`
**行号**: 144
**严重程度**: 🟠 高

**问题代码**:
```python
# 长时间没有更新背景车时，退回到原始路径
if last_obs == ros_msg.obs:
    new_obs_time += 1
else:
    new_obs_time = 0
last_obs = ros_msg.obs  # ❌ 引用赋值，不是深拷贝
```

**错误分析**:
- Python 中字典赋值是引用传递，不是值拷贝
- `last_obs` 和 `ros_msg.obs` 指向同一个对象
- 当 `ros_msg.obs` 更新时，`last_obs` 也会同时改变
- 导致 `last_obs == ros_msg.obs` 永远为 `True`

**演示**:
```python
# 错误行为演示
a = {'x': 1}
b = a          # 引用赋值
a['x'] = 2
print(b == a)  # 输出: True（b 也变成了 {'x': 2}）

# 正确行为
import copy
b = copy.deepcopy(a)  # 深拷贝
a['x'] = 3
print(b == a)  # 输出: False（b 仍然是 {'x': 2}）
```

**正确代码**:
```python
import copy  # 在文件开头添加

# 在第 144 行
if last_obs == ros_msg.obs:
    new_obs_time += 1
else:
    new_obs_time = 0
last_obs = copy.deepcopy(ros_msg.obs)  # ✓ 正确：深拷贝
```

**影响分析**:
- 第 146-155 行的 20 秒超时路径恢复逻辑完全失效
- 当障碍物数据长时间不更新时，无法自动恢复到原始路径
- 可能导致车辆一直在避障路径上行驶，无法回到最优路径
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #5: curvature 函数边界检查错误

**文件**: `planner/IDM/idm.py`
**行号**: 437
**严重程度**: 🟠 高

**问题代码**:
```python
def curvature(self, idx):
    if idx < 1.1 or idx > len(self.route) - 2.1:  # ❌ 错误的边界
        return 0.0

    A = self.route[idx - 2]  # 需要 idx >= 2
    B = self.route[idx]
    C = self.route[idx + 2]  # 需要 idx <= len-3
```

**错误分析**:
1. 使用浮点数 `1.1` 和 `2.1` 做索引边界判断不规范
2. 函数需要访问 `idx-2` 和 `idx+2`，所以：
   - 最小索引应该是 2（保证 `idx-2 >= 0`）
   - 最大索引应该是 `len-3`（保证 `idx+2 <= len-1`）
3. 当 `idx == 1` 或 `idx == len-2` 时，边界检查失效

**正确代码**:
```python
def curvature(self, idx):
    if idx < 2 or idx > len(self.route) - 3:  # ✓ 正确的边界
        return 0.0

    A = self.route[idx - 2]
    B = self.route[idx]
    C = self.route[idx + 2]
```

**影响分析**:
- 路径长度 < 5 时，会触发 `IndexError`
- 边界条件下可能访问越界索引，导致程序崩溃
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #6: curvature 边界条件不一致

**文件**: `planner/IDM/idm.py`
**行号**: 880
**严重程度**: 🟠 高

**问题代码**:
```python
if near_idx_f < self.route.shape[0] - 2:  # ❌ 应该是 -3
    kappa_f2 = self.curvature(near_idx_f + 2)
else:
    kappa_f2 = kappa_f
```

**错误分析**:
- `curvature` 函数需要访问 `idx+2`
- 根据 Bug #5 的修复，`curvature` 的最大有效索引是 `len-3`
- 所以调用 `curvature(near_idx_f + 2)` 时，需要 `near_idx_f + 2 <= len-3`
- 即 `near_idx_f <= len-5`，或者说 `near_idx_f < len-4`

但实际上更安全的做法是：
- `near_idx_f + 2` 作为参数传入 `curvature`
- `curvature` 内部需要 `(near_idx_f + 2) + 2 <= len-1`
- 即 `near_idx_f + 4 <= len-1`，所以 `near_idx_f < len-4`

**正确代码**:
```python
if near_idx_f < self.route.shape[0] - 4:  # ✓ 更安全的边界
    kappa_f2 = self.curvature(near_idx_f + 2)
else:
    kappa_f2 = kappa_f
```

**影响分析**:
- 路径末端可能触发 `IndexError`
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #7: re_planning_with_static 索引越界风险

**文件**: `planner/IDM/idm.py`
**行号**: 647, 664
**严重程度**: 🟠 高

**问题代码**:
```python
scene_idx = np.searchsorted(scene_num_points, current_closest_idx, side='right')
# scene_idx 的范围是 [0, len(scene_num_points)]

# 第 664 行
closest_idx, min_distance = get_point_in_line(
    point,
    self.local_paths_points_list[scene_idx]  # ❌ 可能越界
)
```

**错误分析**:
- `np.searchsorted(..., side='right')` 返回值范围是 `[0, len(array)]`
- 当 `current_closest_idx` 大于数组所有元素时，返回 `len(array)`
- 访问 `self.local_paths_points_list[len(list)]` 会越界

**正确代码**:
```python
scene_idx = np.searchsorted(scene_num_points, current_closest_idx, side='right')
scene_idx = min(scene_idx, len(self.local_paths_points_list) - 1)  # ✓ 添加边界限制
```

**影响分析**:
- 当车辆行驶到最后一个场景段时会抛出 `IndexError`
- 导致避障规划失败，程序崩溃
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #8: re_planning_with_static 索引计算可能错误

**文件**: `planner/IDM/idm.py`
**行号**: 709, 730
**严重程度**: 🟠 高

**问题代码**:
```python
# 第 709 行（左侧避障）
new_point = self.all_data_dict[lid]["center_vertices_utm"][
    broken_closest_idx - self.num_points_list[scene_idx][lane_idx-1]
]

# 第 730 行（右侧避障，代码结构相同）
new_point = self.all_data_dict[lid]["center_vertices_utm"][
    broken_closest_idx - self.num_points_list[scene_idx][lane_idx-1]
]
```

**错误分析**:
- `self.num_points_list` 的结构需要验证
- 根据上下文，它似乎是嵌套列表结构
- 索引计算 `broken_closest_idx - self.num_points_list[scene_idx][lane_idx-1]` 可能有误
- 需要确认：
  - `num_points_list[scene_idx]` 是否是列表
  - `lane_idx-1` 的边界是否安全

**需要进一步调查**:
- 检查 `init_route` 函数中 `num_points_list` 的构建逻辑
- 验证索引计算的正确性

**影响分析**:
- 避障时选择错误的路径点
- 可能导致轨迹规划异常、车辆偏离正常路径
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #9: 时间戳匹配功能被注释

**文件**: `demo/RosMsg.py`
**行号**: 53-54
**严重程度**: 🟠 高

**问题代码**:
```python
def UpdateObs(self, data):
    """更新从车数据"""
    # time match
    # now_time = time.time()# * 1000
    # if np.abs(now_time - data.header.time_stamp) > 2:
    #     print('obs time stamp not match')
```

**错误分析**:
- 时间戳匹配检查被完全注释掉
- GPS 数据和障碍物数据可能来自不同时刻
- ROS 消息的时间戳应该被验证

**正确代码**:
```python
def UpdateObs(self, data):
    """更新从车数据"""
    # 时间戳匹配检查
    now_time = time.time()
    if hasattr(data, 'timestamp') and abs(now_time - data.timestamp) > 2.0:
        print(f'警告: 障碍物数据时间戳不匹配，差值 {abs(now_time - data.timestamp):.2f}s')
        # 可选：返回或标记数据为过期
```

**影响分析**:
- 可能使用时间不匹配的数据进行规划
- 例如：使用 1 秒前的主车位置和当前的障碍物位置
- 导致碰撞风险计算不准确
- 严重程度：⭐⭐⭐⭐ (4/5)

---

### Bug #10: 调试打印语句错误

**文件**: `planner/IDM/idm.py`
**行号**: 635
**严重程度**: 🟠 高（影响调试）

**问题代码**:
```python
print('yaw_ego',yaw_ego,'yaw_obs','key',yaw_obs)
#                          ^^^^^^^^ ^^^^^ 这两个是字符串，不是变量
```

**错误分析**:
- `'yaw_obs'` 和 `'key'` 被当作字符串打印，而不是变量值
- 输出会是：`yaw_ego 1.5708 yaw_obs key 3.1416`
- 无法看到实际的 `yaw_obs` 值和 `key` 值

**正确代码**:
```python
print('yaw_ego',yaw_ego,'yaw_obs',yaw_obs,'key',key)
#                         去掉引号 ^^^^^^^      ^^^ 去掉引号
```

**影响分析**:
- 调试信息错误，难以诊断静态障碍物检测问题
- 严重程度：⭐⭐⭐ (3/5)

---

## 🟡 中级别 Bug

### Bug #11: 列表访问无边界检查

**文件**: `demo/start_main.py`
**行号**: 33-46
**严重程度**: 🟡 中

**问题代码**:
```python
def UpdateObs(ego, obss, bobs):
    # 直接访问 ego 的索引，假设至少有 8 个元素
    ego_x, ego_y = lonlat2xy(ego[1], ego[2], inverse=False)
    observation.ego_info.x = ego_x
    observation.ego_info.lon = ego[1]
    observation.ego_info.lat = ego[2]
    observation.ego_info.v = ego[3]
    observation.ego_info.a = ego[4]
    observation.ego_info.yaw = ego[5]
```

**错误分析**:
- 假设 `ego` 列表至少有 6 个元素
- 如果 ROS 消息异常或数据不完整，会抛出 `IndexError`

**正确代码**:
```python
def UpdateObs(ego, obss, bobs):
    # 添加边界检查
    if len(ego) < 6:
        print(f"警告: ego 数据不完整，长度 {len(ego)} < 6")
        return observation

    ego_x, ego_y = lonlat2xy(ego[1], ego[2], inverse=False)
    # ... 其余代码
```

**影响分析**:
- ROS 消息异常时程序崩溃
- 严重程度：⭐⭐⭐ (3/5)

---

### Bug #12: 字典键访问无检查

**文件**: `demo/start_main.py`
**行号**: 89
**严重程度**: 🟡 中

**问题代码**:
```python
for id, bmsg in bobs.items():
    observation.broken_vehicle[obj_name].width = bmsg['width'] / 100
    observation.broken_vehicle[obj_name].length = bmsg['length'] / 100
    # 假设字典一定有这些键
```

**错误分析**:
- 直接访问 `bmsg['width']` 和 `bmsg['length']`
- 如果键不存在会抛出 `KeyError`

**正确代码**:
```python
for id, bmsg in bobs.items():
    obj_name = str(id)
    observation.broken_vehicle[obj_name] = ObjectStatus()
    observation.broken_vehicle[obj_name].v = 0

    # 使用 .get() 提供默认值
    observation.broken_vehicle[obj_name].width = bmsg.get('width', 200) / 100
    observation.broken_vehicle[obj_name].length = bmsg.get('length', 500) / 100

    # 或者使用 try-except
    try:
        observation.broken_vehicle[obj_name].x, observation.broken_vehicle[obj_name].y = \
            lonlat2xy(bmsg['lon'], bmsg['lat'], inverse=False)
    except KeyError as e:
        print(f"警告: 故障车数据缺少键 {e}")
        continue
```

**影响分析**:
- 数据格式异常时程序崩溃
- 严重程度：⭐⭐⭐ (3/5)

---

### Bug #13: UTM zone 参数无验证

**文件**: `demo/start_main.py`
**行号**: 15, 29
**严重程度**: 🟡 中

**问题代码**:
```python
zone_num = config.getint('settings', 'zone_num')  # 第 15 行

# 第 29 行
lonlat2xy = Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')
```

**错误分析**:
- 直接从配置文件读取 `zone_num`，未验证有效性
- UTM zone 的有效范围是 1-60
- 错误的 zone 会导致坐标转换偏差数百公里

**正确代码**:
```python
zone_num = config.getint('settings', 'zone_num')

# 添加参数验证
if not (1 <= zone_num <= 60):
    raise ValueError(f"无效的 UTM zone: {zone_num}，有效范围是 1-60")

lonlat2xy = Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')
print(f"使用 UTM Zone {zone_num} 进行坐标转换")
```

**影响分析**:
- 配置错误时坐标转换完全错误
- 导致路径规划失败
- 严重程度：⭐⭐⭐ (3/5)

---

### Bug #14: ego 数据结构注释不一致

**文件**: `demo/RosMsg.py`
**行号**: 16 vs 38-41
**严重程度**: 🟡 中

**问题代码**:
```python
# 第 16 行注释
self.ego = [0, 0, 0, 0, 0, 0, 2, 5, 0, 0]
# 主车，[frame_number, lon, lat, v, a, yaw, width, length, utmx, utmy]
# 注释说有 10 个元素

# 第 38-41 行实际赋值
self.ego = [data.timestamp, data.lon, data.lat, data.velocity,
            math.sqrt(data.accx ** 2 + data.accy ** 2),
            data.heading, data.speedN, data.speedE]
# 实际只有 8 个元素，且顺序与注释不符
```

**错误分析**:
- 注释与实际代码不一致
- 可能导致其他代码误用数据结构

**正确代码**:
```python
# 更新注释使其与实际一致
self.ego = [0, 0, 0, 0, 0, 0, 0, 0]
# 主车数据: [timestamp, lon, lat, velocity, acc_magnitude, heading, speedN, speedE]

# 或者补齐数据结构
# self.ego = [data.timestamp, data.lon, data.lat, data.velocity,
#             math.sqrt(data.accx ** 2 + data.accy ** 2),
#             data.heading, 2, 5, utm_x, utm_y]  # 添加 width, length, utm坐标
```

**影响分析**:
- 可能导致代码误用错误的索引
- 严重程度：⭐⭐ (2/5)

---

### Bug #15: find_nearest_point 硬编码阈值

**文件**: `planner/IDM/idm.py`
**行号**: 304
**严重程度**: 🟡 中

**问题代码**:
```python
# 距离过大则重新全局匹配
if distances[local_idx] < 3:  # ❌ 硬编码阈值 3
    nearest_index = start + local_idx
else:
    # 全局匹配
    all_distances = np.linalg.norm(points - new_point, axis=1)
    nearest_index = np.argmin(all_distances)
```

**错误分析**:
- 阈值 3 米是硬编码的
- 不同场景可能需要不同的阈值
- 路径点采样密度不同时，固定阈值不合理

**正确代码**:
```python
# 方案1: 改为配置参数
# 在 config.ini 中添加
# [settings]
# nearest_point_threshold = 3.0

# 在 __init__ 中读取
self.nearest_point_threshold = config.getfloat('settings', 'nearest_point_threshold')

# 使用
if distances[local_idx] < self.nearest_point_threshold:
    nearest_index = start + local_idx

# 方案2: 动态计算阈值（基于路径点间距）
avg_spacing = np.mean(np.linalg.norm(np.diff(points, axis=0), axis=1))
threshold = avg_spacing * 2  # 两倍平均间距
```

**影响分析**:
- 路径点密集时可能频繁触发全局匹配，影响性能
- 路径点稀疏时可能匹配不准确
- 严重程度：⭐⭐ (2/5)

---

### Bug #16: ROS 回调无线程同步

**文件**: `demo/RosMsg.py` 和 `demo/start_main.py`
**行号**: 多处
**严重程度**: 🟡 中

**问题描述**:
- ROS 的 Subscriber 回调函数在单独的线程中运行
- `start_main.py` 的主循环直接读取 `ros_msg.obs`、`ros_msg.ego` 等
- 没有使用锁（`threading.Lock`）保护共享数据

**潜在问题**:
```python
# RosMsg.py 中（在回调线程中）
def UpdateObs(self, data):
    self.obs = {...}  # 修改共享数据

# start_main.py 中（在主线程中）
obs = UpdateObs(ros_msg.ego, ros_msg.obs, ...)  # 读取共享数据
# 可能读到一半被修改的数据
```

**正确代码**:
```python
# 在 RosMsg.py 中添加锁
import threading

class RosMsg():
    def __init__(self):
        self.lock = threading.Lock()
        self.ego = [0, 0, 0, 0, 0, 0, 2, 5, 0, 0]
        self.obs = {}
        # ... 其他初始化

    def UpdateObs(self, data):
        with self.lock:  # 获取锁
            self.obs = {...}
            # ... 更新数据

    def UpdateEgo(self, data):
        with self.lock:
            self.ego = [...]

# 在 start_main.py 中
with ros_msg.lock:  # 获取锁
    ego_copy = ros_msg.ego.copy()
    obs_copy = copy.deepcopy(ros_msg.obs)

# 使用拷贝后的数据
obs = UpdateObs(ego_copy, obs_copy, ...)
```

**影响分析**:
- 竞态条件可能导致读取不一致的数据
- 例如：读取 ego 时正在被更新，可能得到部分旧值部分新值
- 严重程度：⭐⭐⭐ (3/5)

---

## 🟢 低级别 Bug

### Bug #17: 未使用的变量

**文件**: `demo/start_main.py`
**行号**: 98
**严重程度**: 🟢 低

**问题代码**:
```python
def start_main():
    first = True  # ❌ 定义了但从未使用
    # ... 后续代码中没有对 first 的任何引用
```

**正确代码**:
```python
def start_main():
    # 删除未使用的变量
    # first = True
```

**影响分析**:
- 仅影响代码可读性，不影响功能
- 严重程度：⭐ (1/5)

---

### Bug #18: 初始 obs 为空可能导致第一帧规划失败

**文件**: `demo/start_main.py`
**行号**: 106
**严重程度**: 🟢 低

**问题代码**:
```python
obs = Observation()  # 初始化为空 Observation

last_time = time.monotonic()
while True:
    # ...
    if len(ros_msg.ego) != 0:
        # 第一次循环时，obs 仍然是初始的空值
        action = demo_planner.act(obs, ros_msg.light)
```

**错误分析**:
- 第一次循环时，`obs` 还没有被 `UpdateObs` 更新
- IDM 规划器可能收到空的观测数据

**正确代码**:
```python
obs = Observation()
first_loop = True  # 添加首次循环标志

while True:
    if len(ros_msg.ego) != 0:
        if len(scene_info.dict) != 0:
            obs = UpdateObs(ros_msg.ego, ros_msg.obs, ros_msg.broken_vehicle)

            # 首次循环检查
            if first_loop:
                print("首次规划，观测数据已更新")
                first_loop = False

            action = demo_planner.act(obs, ros_msg.light)
```

**影响分析**:
- 第一帧可能输出不准确的控制指令
- 但通常影响不大（很快会被后续帧覆盖）
- 严重程度：⭐ (1/5)

---

## 📋 修复建议优先级

### 立即修复（影响安全和算法正确性）
1. ✅ **Bug #1**: 速度计算错误
2. ✅ **Bug #2**: static_list 索引错误
3. ✅ **Bug #3**: 曲率变量混淆
4. ✅ **Bug #4**: 深拷贝缺失

### 高优先级（防止程序崩溃）
5. ✅ **Bug #5**: curvature 边界检查
6. ✅ **Bug #6**: curvature 边界条件
7. ✅ **Bug #7**: re_planning 索引越界
8. ✅ **Bug #8**: re_planning 索引计算
9. ✅ **Bug #9**: 时间戳匹配
10. ✅ **Bug #10**: 打印语句

### 中等优先级（提高鲁棒性）
11. ✅ **Bug #11**: 边界检查
12. ✅ **Bug #12**: 字典键检查
13. ✅ **Bug #13**: 参数验证
14. ✅ **Bug #14**: 注释一致性
15. ✅ **Bug #15**: 硬编码阈值
16. ✅ **Bug #16**: 线程同步

### 低优先级（代码质量）
17. ✅ **Bug #17**: 未使用变量
18. ✅ **Bug #18**: 初始化检查

---

## 📌 下一步行动

请审阅此报告，然后告诉我你希望修复哪些级别的 Bug：
- **全部修复**（推荐）
- **仅严重 + 高级别**（最小必要修复）
- **自定义选择**（指定具体的 Bug 编号）

修复时将添加调试日志以便后续问题排查。
