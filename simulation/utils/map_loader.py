#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
地图加载器

从pkl文件加载车道数据，构建KDTree以支持快速最近车道查询。
"""

import pickle
import numpy as np
from scipy.spatial import KDTree

# 处理相对导入和直接运行的情况
try:
    from .coord_utils import create_lonlat2xy
except ImportError:
    from coord_utils import create_lonlat2xy


class MapLoader:
    """
    地图数据加载和管理类

    主要功能:
    - 加载pkl格式的地图数据
    - 将经纬度坐标转换为UTM坐标
    - 构建KDTree加速最近车道查询
    - 提供车道可视化接口
    """

    def __init__(self, map_pkl_path, zone_num=51):
        """
        初始化地图加载器

        参数:
            map_pkl_path (str): pkl地图文件路径
            zone_num (int): UTM区域编号（上海=51, 北京=50, 西安=49）
        """
        self.map_pkl_path = map_pkl_path
        self.zone_num = zone_num
        self.lonlat2xy = create_lonlat2xy(zone_num)

        # 数据容器
        self.all_data_dict = None  # 原始地图数据
        self.lanes_info = None     # 车道属性信息（不含坐标）
        self.paths_points = None   # 车道中心线UTM坐标 {lane_id: (n,2) array}
        self.kdtree = None         # KDTree索引
        self.lane_indices = None   # KDTree点对应的车道ID

        self._load_map()
        self._build_kdtree()

    def _load_map(self):
        """
        从pkl文件加载地图数据并转换坐标系

        异常:
            FileNotFoundError: 如果pkl文件不存在
            KeyError: 如果pkl数据格式不正确
        """
        # 加载pkl文件
        with open(self.map_pkl_path, 'rb') as f:
            self.all_data_dict = pickle.load(f)

        # 分离坐标和属性信息
        self.lanes_info = {}
        self.paths_points = {}

        for lane_id, lane_data in self.all_data_dict.items():
            # 提取中心线坐标（经纬度）
            center_vertices = lane_data.get('center_vertices', None)
            if center_vertices is None:
                continue

            # 转换为numpy数组
            if not isinstance(center_vertices, np.ndarray):
                center_vertices = np.array(center_vertices)

            # 转换为UTM坐标
            lons = center_vertices[:, 0]
            lats = center_vertices[:, 1]
            x, y = self.lonlat2xy(lons, lats, inverse=False)
            utm_coords = np.column_stack([x, y])

            # 存储
            self.paths_points[lane_id] = utm_coords

            # 存储车道属性（排除center_vertices）
            self.lanes_info[lane_id] = {
                k: v for k, v in lane_data.items()
                if k != 'center_vertices'
            }

    def _build_kdtree(self):
        """
        构建KDTree索引用于快速最近车道查询

        参考tools.py中的build_lane_kdtree实现
        """
        all_points = []
        lane_indices = []

        for lane_id, points in self.paths_points.items():
            all_points.append(points)
            lane_indices.extend([lane_id] * len(points))

        # 合并所有点并构建KDTree
        points_array = np.vstack(all_points)
        self.kdtree = KDTree(points_array)
        self.lane_indices = np.array(lane_indices)

    def find_nearest_lane(self, position, k=1):
        """
        查找距离给定位置最近的车道

        参数:
            position (array-like): 位置坐标 [x, y] (UTM)
            k (int): 返回最近的k个车道

        返回:
            tuple: (distances, lane_ids) 距离数组和车道ID数组
        """
        distances, indices = self.kdtree.query(position, k=k)

        # 处理k=1的情况，确保返回数组
        if k == 1:
            distances = np.array([distances])
            indices = np.array([indices])

        # 获取车道ID（转换为Python字符串列表避免numpy截断）
        lane_ids = [str(self.lane_indices[idx]) for idx in indices]

        return distances, lane_ids

    def get_lane_centerline(self, lane_id):
        """
        获取指定车道的中心线坐标

        参数:
            lane_id (str): 车道ID

        返回:
            numpy.ndarray: 车道中心线坐标数组 (n, 2)
        """
        return self.paths_points.get(lane_id, None)

    def get_lane_info(self, lane_id):
        """
        获取指定车道的属性信息

        参数:
            lane_id (str): 车道ID

        返回:
            dict: 车道属性字典（length, left_color, right_color等）
        """
        return self.lanes_info.get(lane_id, None)

    def visualize_lanes(self, ax, lane_ids=None, color='gray',
                       linewidth=1.0, alpha=0.5):
        """
        在Matplotlib轴上可视化车道

        参数:
            ax (matplotlib.axes.Axes): Matplotlib轴对象
            lane_ids (list): 要绘制的车道ID列表，None表示绘制所有车道
            color (str): 车道线颜色
            linewidth (float): 线宽
            alpha (float): 透明度
        """
        if lane_ids is None:
            lane_ids = self.paths_points.keys()

        for lane_id in lane_ids:
            centerline = self.get_lane_centerline(lane_id)
            if centerline is not None and len(centerline) > 0:
                ax.plot(centerline[:, 0], centerline[:, 1],
                       color=color, linewidth=linewidth,
                       alpha=alpha, zorder=1)

    def get_all_lane_ids(self):
        """
        获取所有车道ID列表

        返回:
            list: 车道ID列表
        """
        return list(self.paths_points.keys())

    def visualize_map_with_latlon(self, lane_ids=None, color='blue',
                                   linewidth=0.8, alpha=0.6,
                                   figsize=(14, 14), save_path=None,
                                   show=False, title='Map Visualization'):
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
        try:
            import matplotlib.pyplot as plt
            from matplotlib.ticker import FuncFormatter
        except ImportError:
            print("  [ERROR] matplotlib未安装")
            return None, None

        try:
            from .coord_utils import convert_point_to_lonlat
        except ImportError:
            from coord_utils import convert_point_to_lonlat

        # 创建图形
        fig, ax = plt.subplots(figsize=figsize)

        # 绘制车道（使用UTM坐标）
        if lane_ids is None:
            lane_ids = self.paths_points.keys()

        for lane_id in lane_ids:
            centerline = self.get_lane_centerline(lane_id)
            if centerline is not None and len(centerline) > 0:
                ax.plot(centerline[:, 0], centerline[:, 1],
                       color=color, linewidth=linewidth,
                       alpha=alpha, zorder=1)

        # 获取当前坐标轴范围（UTM坐标）
        xlim = ax.get_xlim()
        ylim = ax.get_ylim()

        # 创建格式化函数：将UTM坐标转换为经纬度显示
        def utm_to_lon_formatter(x, pos):
            """将UTM x坐标转换为经度显示"""
            # 使用当前y轴中点作为y坐标
            y_mid = (ylim[0] + ylim[1]) / 2
            lon, _ = convert_point_to_lonlat(x, y_mid, self.zone_num)
            return f'{lon:.5f}'

        def utm_to_lat_formatter(y, pos):
            """将UTM y坐标转换为纬度显示"""
            # 使用当前x轴中点作为x坐标
            x_mid = (xlim[0] + xlim[1]) / 2
            _, lat = convert_point_to_lonlat(x_mid, y, self.zone_num)
            return f'{lat:.5f}'

        # 应用格式化器
        ax.xaxis.set_major_formatter(FuncFormatter(utm_to_lon_formatter))
        ax.yaxis.set_major_formatter(FuncFormatter(utm_to_lat_formatter))

        # 设置标签和标题
        ax.set_xlabel('Longitude (deg)', fontsize=12)
        ax.set_ylabel('Latitude (deg)', fontsize=12)
        ax.set_title(title, fontsize=14, fontweight='bold')
        ax.grid(True, alpha=0.3, linestyle='--')
        ax.axis('equal')

        # 旋转刻度标签以避免重叠
        plt.setp(ax.xaxis.get_majorticklabels(), rotation=45, ha='right')
        plt.setp(ax.yaxis.get_majorticklabels(), rotation=0)

        plt.tight_layout()

        # 保存图片
        if save_path:
            plt.savefig(save_path, dpi=150, bbox_inches='tight')
            print(f"  [OK] Map visualization saved to: {save_path}")

        # 显示图片
        if show:
            plt.show()
        else:
            plt.close(fig)

        return fig, ax

    def __repr__(self):
        """字符串表示"""
        num_lanes = len(self.paths_points) if self.paths_points else 0
        return (f"MapLoader(map='{self.map_pkl_path}', "
                f"zone={self.zone_num}, lanes={num_lanes})")


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("MapLoader 单元测试")
    print("=" * 60)

    # 测试1：加载同济大学地图
    print("\n[测试1] 加载同济大学地图数据")
    try:
        import os
        # 获取当前文件所在目录的上上级目录（项目根目录）
        current_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(os.path.dirname(current_dir))
        map_path = os.path.join(project_root, 'data', 'all_map_data_dict_tongji.pkl')

        map_loader = MapLoader(
            map_pkl_path=map_path,
            zone_num=51
        )
        print(f"  [OK] {map_loader}")
    except Exception as e:
        print(f"  [ERROR] 错误: {e}")
        import sys
        sys.exit(1)

    # 测试2：KDTree查询
    print("\n[测试2] 最近车道查询")
    test_position = np.array([0, 0])  # 原点附近
    distances, lane_ids = map_loader.find_nearest_lane(test_position, k=3)
    print(f"  查询位置: {test_position}")
    print(f"  最近的3个车道:")
    for i, (dist, lane_id) in enumerate(zip(distances, lane_ids), 1):
        print(f"    {i}. Lane {lane_id}: 距离={dist:.2f}m")

    # 测试3：获取车道信息
    print("\n[测试3] 获取车道详细信息")
    first_lane_id = map_loader.get_all_lane_ids()[0]
    centerline = map_loader.get_lane_centerline(first_lane_id)
    lane_info = map_loader.get_lane_info(first_lane_id)
    print(f"  车道ID: {first_lane_id}")
    print(f"  中心线点数: {len(centerline)}")
    print(f"  中心线范围: x=[{centerline[:,0].min():.1f}, {centerline[:,0].max():.1f}], "
          f"y=[{centerline[:,1].min():.1f}, {centerline[:,1].max():.1f}]")
    if lane_info:
        print(f"  车道属性: {list(lane_info.keys())}")

    # 测试4：可视化（需要matplotlib）
    print("\n[测试4] 可视化车道地图 (UTM坐标)")
    try:
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(12, 12))
        map_loader.visualize_lanes(ax, color='blue', linewidth=0.8, alpha=0.6)

        # 标记测试点
        ax.plot(test_position[0], test_position[1],
               'ro', markersize=10, label='测试位置', zorder=5)

        ax.set_xlabel('X (m)', fontsize=12)
        ax.set_ylabel('Y (m)', fontsize=12)
        ax.set_title('同济大学地图 - 车道中心线 (UTM)', fontsize=14)
        ax.grid(True, alpha=0.3)
        ax.legend()
        ax.axis('equal')

        # 保存图片
        output_path = os.path.join(project_root, 'test_map_visualization_utm.png')
        plt.savefig(output_path, dpi=150, bbox_inches='tight')
        print(f"  [OK] UTM地图可视化已保存到: {output_path}")
        plt.close(fig)

    except ImportError:
        print("  [WARN] matplotlib未安装，跳过可视化测试")
    except Exception as e:
        print(f"  [ERROR] 可视化错误: {e}")

    # 测试5：可视化地图并显示经纬度
    print("\n[测试5] 可视化车道地图 (经纬度坐标)")
    try:
        output_path = os.path.join(project_root, 'test_map_visualization_latlon.png')
        fig, ax = map_loader.visualize_map_with_latlon(
            color='blue',
            linewidth=0.8,
            alpha=0.6,
            save_path=output_path,
            show=False,
            title='Tongji University Map - Lane Centerlines'
        )
        if fig is not None:
            print(f"  [OK] 经纬度地图可视化已保存")
        else:
            print(f"  [ERROR] 可视化失败")

    except Exception as e:
        print(f"  [ERROR] 经纬度可视化错误: {e}")
        import traceback
        traceback.print_exc()

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
