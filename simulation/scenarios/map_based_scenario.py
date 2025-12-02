#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
基于高精地图的场景

从高精地图中提取路径作为参考轨迹，支持指定起点和终点。
"""

import numpy as np
import networkx as nx
from typing import List, Tuple

# 处理相对导入
try:
    from .base_scenario import BaseScenario
except ImportError:
    from base_scenario import BaseScenario


class MapBasedScenario(BaseScenario):
    """
    基于高精地图的场景

    从高精地图中的车道网络生成参考轨迹。
    支持指定起点和终点，自动进行全局路径规划。
    """

    def __init__(self,
                 map_loader,
                 start_lon, start_lat,
                 end_lon, end_lat,
                 reference_speed=10.0,
                 name="MapBasedScenario"):
        """
        初始化基于地图的场景

        参数:
            map_loader: MapLoader对象
            start_lon (float): 起点经度
            start_lat (float): 起点纬度
            end_lon (float): 终点经度
            end_lat (float): 终点纬度
            reference_speed (float): 参考速度 (m/s)
            name (str): 场景名称
        """
        super().__init__(name=name)

        self.map_loader = map_loader
        self.start_lon = start_lon
        self.start_lat = start_lat
        self.end_lon = end_lon
        self.end_lat = end_lat
        self.reference_speed = reference_speed

        # 转换起点终点到UTM坐标
        from ..utils.coord_utils import convert_point_to_utm
        self.start_x, self.start_y = convert_point_to_utm(
            start_lon, start_lat, map_loader.zone_num
        )
        self.end_x, self.end_y = convert_point_to_utm(
            end_lon, end_lat, map_loader.zone_num
        )

        # 设置初始状态
        self.start_v = 0.0  # 从静止开始

        # 查找最近车道
        _, start_lane_ids = map_loader.find_nearest_lane([self.start_x, self.start_y], k=1)
        _, end_lane_ids = map_loader.find_nearest_lane([self.end_x, self.end_y], k=1)

        self.start_lane_id = start_lane_ids[0] if len(start_lane_ids) > 0 else None
        self.end_lane_id = end_lane_ids[0] if len(end_lane_ids) > 0 else None

        print(f"  起点最近车道: {self.start_lane_id}")
        print(f"  终点最近车道: {self.end_lane_id}")

        # 构建车道图并进行全局路径规划
        self.lane_path = self._global_path_planning()

        # 生成参考轨迹
        self.generate_reference_trajectory()

        # 计算起始航向
        if len(self.reference_trajectory) >= 2:
            dx = self.reference_trajectory[1, 0] - self.reference_trajectory[0, 0]
            dy = self.reference_trajectory[1, 1] - self.reference_trajectory[0, 1]
            self.start_yaw = np.arctan2(dy, dx)
        else:
            self.start_yaw = 0.0

        # 设置终止条件
        self.max_time = 300.0  # 最大5分钟
        self.goal_tolerance = 3.0  # 到达目标容差

    def _global_path_planning(self):
        """
        全局路径规划：使用Dijkstra算法在车道图中找到最短路径

        返回:
            list: 车道ID序列
        """
        if self.start_lane_id is None or self.end_lane_id is None:
            print("  [WARN] 无法找到起点或终点附近的车道")
            return []

        # 构建车道有向图
        G = nx.DiGraph()

        # 首先添加所有车道作为节点
        for lane_id in self.map_loader.lanes_info.keys():
            G.add_node(lane_id)

        # 然后添加连接关系
        for lane_id, lane_info in self.map_loader.lanes_info.items():
            if 'connect' in lane_info:
                connect = lane_info['connect']
                # 获取车道长度作为权重
                weight = lane_info.get('length', 10.0)

                # 后继车道
                if 'successor' in connect:
                    successors = connect['successor']
                    # 确保是列表
                    if not isinstance(successors, list):
                        successors = [successors] if successors else []

                    for succ_id in successors:
                        if succ_id and succ_id in G:
                            G.add_edge(lane_id, succ_id, weight=weight)

        print(f"  车道图节点数: {G.number_of_nodes()}")
        print(f"  车道图边数: {G.number_of_edges()}")

        # 检查起点终点是否在图中
        if self.start_lane_id not in G:
            print(f"  [WARN] 起点车道 {self.start_lane_id} 不在车道图中")
            # 尝试找到最近的替代车道
            start_centerline = self.map_loader.get_lane_centerline(self.start_lane_id)
            if start_centerline is not None:
                # 使用起始车道
                return [self.start_lane_id]
            return []

        if self.end_lane_id not in G:
            print(f"  [WARN] 终点车道 {self.end_lane_id} 不在车道图中")
            return [self.start_lane_id]

        # 如果起点和终点是同一条车道
        if self.start_lane_id == self.end_lane_id:
            print(f"  起点和终点在同一条车道上")
            return [self.start_lane_id]

        # 使用Dijkstra算法寻找最短路径
        try:
            path = nx.shortest_path(G, self.start_lane_id, self.end_lane_id, weight='weight')
            print(f"  找到路径，途经 {len(path)} 条车道")
            return path
        except nx.NetworkXNoPath:
            print(f"  [WARN] 无法找到从 {self.start_lane_id} 到 {self.end_lane_id} 的路径")
            # 返回起点车道，至少可以在起点附近行驶
            return [self.start_lane_id]

    def generate_reference_trajectory(self):
        """
        从车道路径生成参考轨迹

        返回:
            numpy.ndarray: 参考轨迹 (N, 4) [x, y, yaw, v_ref]
        """
        if not self.lane_path:
            print("  [WARN] 车道路径为空，使用起点作为轨迹")
            self.reference_trajectory = np.array([[self.start_x, self.start_y, 0.0, 0.0]])
            return self.reference_trajectory

        # 收集所有车道的中心线点
        all_points = []

        for lane_id in self.lane_path:
            centerline = self.map_loader.get_lane_centerline(lane_id)
            if centerline is not None and len(centerline) > 0:
                all_points.append(centerline)

        if not all_points:
            print("  [WARN] 无法获取车道中心线点")
            self.reference_trajectory = np.array([[self.start_x, self.start_y, 0.0, 0.0]])
            return self.reference_trajectory

        # 合并所有点
        trajectory_points = np.vstack(all_points)

        # 计算每个点的航向角（从相邻点计算）
        yaws = []
        for i in range(len(trajectory_points)):
            if i < len(trajectory_points) - 1:
                dx = trajectory_points[i+1, 0] - trajectory_points[i, 0]
                dy = trajectory_points[i+1, 1] - trajectory_points[i, 1]
                yaw = np.arctan2(dy, dx)
            else:
                # 最后一个点使用前一个点的航向
                yaw = yaws[-1] if yaws else 0.0
            yaws.append(yaw)

        yaws = np.array(yaws)

        # 设置参考速度（末端减速）
        num_points = len(trajectory_points)
        v_ref = np.full(num_points, self.reference_speed)

        # 末端20米开始减速
        decel_distance = 20.0
        distances_to_end = np.sqrt(
            (trajectory_points[:, 0] - self.end_x)**2 +
            (trajectory_points[:, 1] - self.end_y)**2
        )

        decel_mask = distances_to_end <= decel_distance
        if np.any(decel_mask):
            decel_indices = np.where(decel_mask)[0]
            for idx in decel_indices:
                # 线性减速
                v_ref[idx] = self.reference_speed * (distances_to_end[idx] / decel_distance)

        # 组合成轨迹
        self.reference_trajectory = np.column_stack([
            trajectory_points[:, 0],
            trajectory_points[:, 1],
            yaws,
            v_ref
        ])

        print(f"  生成参考轨迹: {len(self.reference_trajectory)} 个点")
        print(f"  轨迹长度: {self._calculate_path_length():.1f} m")

        return self.reference_trajectory

    def _calculate_path_length(self):
        """计算参考轨迹的总长度"""
        if self.reference_trajectory is None or len(self.reference_trajectory) < 2:
            return 0.0

        dx = np.diff(self.reference_trajectory[:, 0])
        dy = np.diff(self.reference_trajectory[:, 1])
        return float(np.sum(np.sqrt(dx**2 + dy**2)))

    def get_waypoints_for_planner(self):
        """
        为规划器生成waypoints格式

        返回:
            list: [[lon, lat, angle, speed_limit, site_type], ...]
        """
        from ..utils.coord_utils import convert_point_to_lonlat

        waypoints = []
        for i in range(len(self.reference_trajectory)):
            x, y, yaw, v = self.reference_trajectory[i]
            # 转换回经纬度
            lon, lat = convert_point_to_lonlat(x, y, self.map_loader.zone_num)
            waypoints.append([lon, lat, yaw, v, 0])

        return waypoints

    def __repr__(self):
        """字符串表示"""
        path_length = self._calculate_path_length()
        return (f"MapBasedScenario(name='{self.name}', "
                f"start=({self.start_lon:.6f}, {self.start_lat:.6f}), "
                f"end=({self.end_lon:.6f}, {self.end_lat:.6f}), "
                f"lanes={len(self.lane_path)}, "
                f"path_length={path_length:.1f}m, "
                f"points={len(self.reference_trajectory)})")


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("MapBasedScenario 单元测试")
    print("=" * 60)

    print("\n[测试] 需要MapLoader和实际地图数据")
    print("  请参考main.py中的完整示例")

    print("\n" + "=" * 60)
    print("测试完成！")
    print("=" * 60)
