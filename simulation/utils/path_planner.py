#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
全局路径规划器

提供独立的路径规划功能，可以在高精地图上规划从起点到终点的路径。
使用planner/IDM/tools.py中的A*算法进行路径规划。
"""

import numpy as np
import sys
import os
from typing import List, Tuple, Optional

# 添加项目根目录到路径
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

# 导入planner中的路径规划工具
from planner.IDM.tools import (
    build_lane_graph_from_dict,
    global_planning,
    local_planning
)

# 处理相对导入
try:
    from .coord_utils import convert_point_to_utm, convert_point_to_lonlat
except ImportError:
    from coord_utils import convert_point_to_utm, convert_point_to_lonlat


class GlobalPathPlanner:
    """
    全局路径规划器

    基于高精地图的车道网络进行全局路径规划（A*算法）
    使用planner/IDM/tools.py中的实现，考虑车道线类型和换道规则
    """

    def __init__(self, map_loader):
        """
        初始化路径规划器

        参数:
            map_loader: MapLoader对象
        """
        self.map_loader = map_loader
        self.zone_num = map_loader.zone_num

        # 路径规划结果
        self.start_lon = None
        self.start_lat = None
        self.end_lon = None
        self.end_lat = None
        self.start_x = None
        self.start_y = None
        self.end_x = None
        self.end_y = None
        self.start_lane_id = None
        self.end_lane_id = None
        self.lane_path = None
        self.path_centerline = None
        self.lane_graph = None
        self.total_cost = None

        # 构建车道图（使用planner/IDM/tools.py中的函数）
        # 这个图考虑了车道线类型和颜色，支持换道规则
        self.lane_graph = build_lane_graph_from_dict(map_loader.all_data_dict)

    def plan_path(self, start_lon, start_lat, end_lon, end_lat, verbose=True):
        """
        规划从起点到终点的全局路径

        参数:
            start_lon (float): 起点经度
            start_lat (float): 起点纬度
            end_lon (float): 终点经度
            end_lat (float): 终点纬度
            verbose (bool): 是否输出详细信息

        返回:
            dict: 包含路径信息的字典，如果规划失败返回None
        """
        if verbose:
            print("\n" + "=" * 70)
            print("Global Path Planning")
            print("=" * 70)

        # 保存起点终点
        self.start_lon = start_lon
        self.start_lat = start_lat
        self.end_lon = end_lon
        self.end_lat = end_lat

        # 转换到UTM坐标
        self.start_x, self.start_y = convert_point_to_utm(
            start_lon, start_lat, self.zone_num
        )
        self.end_x, self.end_y = convert_point_to_utm(
            end_lon, end_lat, self.zone_num
        )

        if verbose:
            print(f"\n[Step 1] Coordinate Conversion")
            print(f"  Start: ({start_lon:.6f}, {start_lat:.6f}) -> ({self.start_x:.2f}, {self.start_y:.2f})")
            print(f"  End: ({end_lon:.6f}, {end_lat:.6f}) -> ({self.end_x:.2f}, {self.end_y:.2f})")

            # 计算直线距离
            straight_distance = np.sqrt(
                (self.end_x - self.start_x)**2 +
                (self.end_y - self.start_y)**2
            )
            print(f"  Straight-line distance: {straight_distance:.2f} m")

        # 查找最近车道
        if verbose:
            print(f"\n[Step 2] Find Nearest Lanes")

        _, start_lane_ids = self.map_loader.find_nearest_lane(
            [self.start_x, self.start_y], k=1
        )
        _, end_lane_ids = self.map_loader.find_nearest_lane(
            [self.end_x, self.end_y], k=1
        )

        self.start_lane_id = start_lane_ids[0] if len(start_lane_ids) > 0 else None
        self.end_lane_id = end_lane_ids[0] if len(end_lane_ids) > 0 else None

        if verbose:
            print(f"  Start lane: {self.start_lane_id}")
            print(f"  End lane: {self.end_lane_id}")

        if self.start_lane_id is None or self.end_lane_id is None:
            if verbose:
                print(f"  [ERROR] Cannot find lanes near start/end points")
            return None

        # 使用A*算法规划路径
        if verbose:
            print(f"\n[Step 3] Plan Path with A* Algorithm")

        self.lane_path, self.total_cost = self._plan_with_astar(verbose=verbose)

        if not self.lane_path:
            if verbose:
                print(f"  [ERROR] Path planning failed")
            return None

        # 生成路径中心线
        if verbose:
            print(f"\n[Step 4] Generate Path Centerline")

        self.path_centerline = self._generate_path_centerline()

        if self.path_centerline is None:
            if verbose:
                print(f"  [ERROR] Cannot generate path centerline")
            return None

        # 计算路径长度
        path_length = self._calculate_path_length()

        if verbose:
            print(f"  Number of path points: {len(self.path_centerline)}")
            print(f"  Path length: {path_length:.2f} m")

        # 返回结果
        result = {
            'success': True,
            'start_lon': start_lon,
            'start_lat': start_lat,
            'end_lon': end_lon,
            'end_lat': end_lat,
            'start_x': self.start_x,
            'start_y': self.start_y,
            'end_x': self.end_x,
            'end_y': self.end_y,
            'start_lane_id': self.start_lane_id,
            'end_lane_id': self.end_lane_id,
            'lane_path': self.lane_path,
            'path_centerline': self.path_centerline,
            'path_length': path_length,
            'path_cost': self.total_cost,  # A*算法计算的代价
            'num_lanes': len(self.lane_path),
            'num_points': len(self.path_centerline)
        }

        if verbose:
            print("\n" + "=" * 70)
            print(f"Path Planning Successful! (A* Algorithm)")
            print(f"  Number of lanes: {result['num_lanes']}")
            print(f"  Total path length: {result['path_length']:.2f} m")
            print(f"  Path cost: {result['path_cost']:.2f}")
            print("=" * 70)

        return result

    def _plan_with_astar(self, verbose=True):
        """
        使用A*算法进行路径规划（调用planner/IDM/tools.py中的函数）

        返回:
            tuple: (车道ID序列, 总代价)
        """
        if verbose:
            print(f"  Lane graph nodes: {self.lane_graph.number_of_nodes()}")
            print(f"  Lane graph edges: {self.lane_graph.number_of_edges()}")

        # 使用planner/IDM/tools.py中的global_planning函数
        # 这个函数使用A*算法，考虑车道线类型和换道规则
        try:
            lane_path, total_cost = global_planning(
                graph=self.lane_graph,
                start_lane_id=self.start_lane_id,
                end_lane_id=self.end_lane_id,
                paths_points=self.map_loader.paths_points
            )

            if lane_path is None:
                if verbose:
                    print(f"  [ERROR] No path found from {self.start_lane_id} to {self.end_lane_id}")
                # 返回单个起点车道作为fallback
                return [self.start_lane_id], 0

            if verbose:
                print(f"  Path found with {len(lane_path)} lanes")
                print(f"  Total cost: {total_cost:.2f}")
                if len(lane_path) <= 10:
                    print(f"  Lane sequence: {' -> '.join(str(x) for x in lane_path)}")
                else:
                    print(f"  Lane sequence: {lane_path[0]} -> ... -> {lane_path[-1]} (total {len(lane_path)} lanes)")

            return lane_path, total_cost

        except Exception as e:
            if verbose:
                print(f"  [ERROR] Path planning failed: {e}")
            return [self.start_lane_id], 0

    def _generate_path_centerline(self):
        """
        从车道路径生成路径中心线

        返回:
            numpy.ndarray: 路径中心线坐标 (N, 2) [x, y]
        """
        if not self.lane_path:
            return None

        # 收集所有车道的中心线点
        all_points = []

        for lane_id in self.lane_path:
            centerline = self.map_loader.get_lane_centerline(lane_id)
            if centerline is not None and len(centerline) > 0:
                all_points.append(centerline)

        if not all_points:
            return None

        # 合并所有点
        path_centerline = np.vstack(all_points)

        return path_centerline

    def _calculate_path_length(self):
        """计算路径总长度"""
        if self.path_centerline is None or len(self.path_centerline) < 2:
            return 0.0

        dx = np.diff(self.path_centerline[:, 0])
        dy = np.diff(self.path_centerline[:, 1])
        return float(np.sum(np.sqrt(dx**2 + dy**2)))

    def visualize_path(self, save_path=None, show=False,
                      figsize=(16, 16), use_latlon=True):
        """
        可视化规划的路径

        参数:
            save_path (str): 保存路径
            show (bool): 是否显示
            figsize (tuple): 图片大小
            use_latlon (bool): 是否使用经纬度坐标显示

        返回:
            tuple: (fig, ax) 图形和轴对象
        """
        if self.lane_path is None or self.path_centerline is None:
            print("[ERROR] Please call plan_path() first")
            return None, None

        try:
            import matplotlib.pyplot as plt
            from matplotlib.patches import FancyArrowPatch
            from matplotlib.ticker import FuncFormatter
        except ImportError:
            print("[ERROR] matplotlib not installed")
            return None, None

        # 创建图形
        fig, ax = plt.subplots(figsize=figsize)

        # 绘制所有车道（背景）
        print("  Drawing map background...")
        self.map_loader.visualize_lanes(
            ax, color='gray', linewidth=0.8, alpha=0.5
        )

        # 绘制规划的路径车道（高亮）
        print("  Drawing planned path...")
        for lane_id in self.lane_path:
            centerline = self.map_loader.get_lane_centerline(lane_id)
            if centerline is not None and len(centerline) > 0:
                ax.plot(centerline[:, 0], centerline[:, 1],
                       color='royalblue', linewidth=3.0, alpha=0.7, zorder=2)

        # 绘制路径中心线（连续）
        ax.plot(self.path_centerline[:, 0], self.path_centerline[:, 1],
               color='dodgerblue', linewidth=2.0, alpha=0.9,
               label='Planned Path', zorder=3)

        # 标记起点
        ax.plot(self.start_x, self.start_y,
               marker='o', markersize=20, color='green',
               markeredgecolor='darkgreen', markeredgewidth=3,
               label='Start', zorder=5)

        # 标记终点
        ax.plot(self.end_x, self.end_y,
               marker='s', markersize=20, color='red',
               markeredgecolor='darkred', markeredgewidth=3,
               label='End', zorder=5)

        # 绘制方向箭头（每隔一定距离）
        arrow_interval = max(10, len(self.path_centerline) // 20)
        for i in range(0, len(self.path_centerline) - 1, arrow_interval):
            x1, y1 = self.path_centerline[i]
            x2, y2 = self.path_centerline[i + 1]

            arrow = FancyArrowPatch(
                (x1, y1), (x2, y2),
                arrowstyle='->', mutation_scale=20,
                color='navy', linewidth=2, alpha=0.6, zorder=4
            )
            ax.add_patch(arrow)

        # 设置坐标轴
        if use_latlon:
            # 使用经纬度坐标
            xlim = ax.get_xlim()
            ylim = ax.get_ylim()

            def utm_to_lon_formatter(x, pos):
                y_mid = (ylim[0] + ylim[1]) / 2
                lon, _ = convert_point_to_lonlat(x, y_mid, self.zone_num)
                return f'{lon:.5f}'

            def utm_to_lat_formatter(y, pos):
                x_mid = (xlim[0] + xlim[1]) / 2
                _, lat = convert_point_to_lonlat(x_mid, y, self.zone_num)
                return f'{lat:.5f}'

            ax.xaxis.set_major_formatter(FuncFormatter(utm_to_lon_formatter))
            ax.yaxis.set_major_formatter(FuncFormatter(utm_to_lat_formatter))

            ax.set_xlabel('Longitude (deg)', fontsize=14, fontweight='bold')
            ax.set_ylabel('Latitude (deg)', fontsize=14, fontweight='bold')

            plt.setp(ax.xaxis.get_majorticklabels(), rotation=45, ha='right')
        else:
            # 使用UTM坐标
            ax.set_xlabel('X (m)', fontsize=14, fontweight='bold')
            ax.set_ylabel('Y (m)', fontsize=14, fontweight='bold')

        # 设置标题
        path_length = self._calculate_path_length()
        title = (f'Global Path Planning Result (A* Algorithm)\n'
                f'Path Length: {path_length:.1f}m, '
                f'Lanes: {len(self.lane_path)}, '
                f'Cost: {self.total_cost:.1f}')
        ax.set_title(title, fontsize=16, fontweight='bold')

        # 图例和网格
        ax.legend(loc='best', fontsize=12, framealpha=0.9)
        ax.grid(True, alpha=0.3, linestyle='--')
        ax.axis('equal')

        plt.tight_layout()

        # 保存
        if save_path:
            plt.savefig(save_path, dpi=150, bbox_inches='tight')
            print(f"  [OK] Path visualization saved to: {save_path}")

        # 显示
        if show:
            plt.show()
        else:
            plt.close(fig)

        return fig, ax


if __name__ == '__main__':
    # 单元测试
    print("=" * 70)
    print("GlobalPathPlanner Unit Test")
    print("=" * 70)

    print("\nThis module works with MapLoader")
    print("Run simulation/example_path_planning.py for complete examples")

    print("\n" + "=" * 70)
