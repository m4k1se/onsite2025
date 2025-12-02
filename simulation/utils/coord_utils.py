#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
坐标转换工具

提供 WGS84 经纬度坐标与 UTM 投影坐标之间的转换功能。
"""

import numpy as np
from pyproj import Proj


def create_lonlat2xy(zone_num):
    """
    创建经纬度到 UTM 坐标的转换器

    参数:
        zone_num (int): UTM 区域编号 (1-60)
            - 北京: zone 50
            - 上海: zone 51

    返回:
        Proj: pyproj 投影对象

    异常:
        ValueError: 如果 zone_num 不在有效范围内
    """
    if not (1 <= zone_num <= 60):
        raise ValueError(f"无效的 UTM zone: {zone_num}，有效范围是 1-60")

    return Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')


def convert_waypoints_to_utm(waypoints, zone_num):
    """
    将途经点列表从经纬度转换为 UTM 坐标

    参数:
        waypoints (list): 途经点列表
            格式: [[lon, lat, angle, speed_limit, site_type], ...]
        zone_num (int): UTM 区域编号

    返回:
        numpy.ndarray: UTM 坐标数组，形状 (N, 2)
            每行是 [x, y]
    """
    lonlat2xy = create_lonlat2xy(zone_num)

    waypoints_array = np.array(waypoints)
    lons = waypoints_array[:, 0]
    lats = waypoints_array[:, 1]

    x, y = lonlat2xy(lons, lats, inverse=False)

    return np.column_stack([x, y])


def convert_point_to_utm(lon, lat, zone_num):
    """
    将单个经纬度点转换为 UTM 坐标

    参数:
        lon (float): 经度
        lat (float): 纬度
        zone_num (int): UTM 区域编号

    返回:
        tuple: (x, y) UTM 坐标
    """
    lonlat2xy = create_lonlat2xy(zone_num)
    x, y = lonlat2xy(lon, lat, inverse=False)
    return (x, y)


def convert_point_to_lonlat(x, y, zone_num):
    """
    将 UTM 坐标转换为经纬度

    参数:
        x (float): UTM x 坐标
        y (float): UTM y 坐标
        zone_num (int): UTM 区域编号

    返回:
        tuple: (lon, lat) 经纬度
    """
    lonlat2xy = create_lonlat2xy(zone_num)
    lon, lat = lonlat2xy(x, y, inverse=True)
    return (lon, lat)


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("坐标转换工具单元测试")
    print("=" * 60)

    # 测试1：创建转换器
    print("\n[测试1] 创建 UTM 转换器 (Zone 51 - 上海)")
    try:
        converter = create_lonlat2xy(51)
        print("  ✓ 转换器创建成功")
    except Exception as e:
        print(f"  ✗ 错误: {e}")

    # 测试2：无效 zone 验证
    print("\n[测试2] 无效 zone 验证 (Zone 100)")
    try:
        converter = create_lonlat2xy(100)
        print("  ✗ 应该抛出异常但没有")
    except ValueError as e:
        print(f"  ✓ 正确捕获异常: {e}")

    # 测试3：单点转换
    print("\n[测试3] 单点转换 (同济大学坐标)")
    lon, lat = 121.50127, 31.29174
    x, y = convert_point_to_utm(lon, lat, 51)
    print(f"  输入: (lon={lon:.5f}, lat={lat:.5f})")
    print(f"  输出: (x={x:.2f}m, y={y:.2f}m)")

    # 反向转换验证
    lon_back, lat_back = convert_point_to_lonlat(x, y, 51)
    print(f"  反向转换: (lon={lon_back:.5f}, lat={lat_back:.5f})")
    print(f"  误差: lon_err={abs(lon-lon_back)*1e6:.2f}×10⁻⁶, "
          f"lat_err={abs(lat-lat_back)*1e6:.2f}×10⁻⁶")

    # 测试4：批量转换
    print("\n[测试4] 批量转换途经点")
    waypoints = [
        [121.20127, 31.29174, 0.0, 0, 0],
        [121.20176, 31.29131, 0.0, 15, 1],
        [121.20186, 31.29138, 0.0, 0, 0]
    ]
    utm_points = convert_waypoints_to_utm(waypoints, 51)
    print(f"  途经点数: {len(waypoints)}")
    print(f"  转换结果形状: {utm_points.shape}")
    for i, (wp, utm) in enumerate(zip(waypoints, utm_points)):
        print(f"    点{i+1}: ({wp[0]:.5f}, {wp[1]:.5f}) → ({utm[0]:.2f}, {utm[1]:.2f})")

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
