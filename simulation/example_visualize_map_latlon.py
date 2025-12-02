#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
地图可视化示例 - 显示经纬度坐标

演示如何使用MapLoader.visualize_map_with_latlon()方法
在地图上显示经纬度坐标而非UTM坐标
"""

import sys
import os

# 添加项目根目录到路径
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from simulation.utils.map_loader import MapLoader


def main():
    """主函数"""
    print("=" * 70)
    print("地图可视化示例 - 显示经纬度坐标")
    print("=" * 70)

    # 1. 加载地图
    print("\n[步骤1] 加载同济大学地图")
    try:
        map_loader = MapLoader(
            map_pkl_path='data/all_map_data_dict_tongji.pkl',
            zone_num=51
        )
        print(f"  [OK] {map_loader}")
    except Exception as e:
        print(f"  [ERROR] 地图加载失败: {e}")
        return False

    # 2. 可视化地图（显示经纬度）
    print("\n[步骤2] 生成地图可视化（经纬度坐标）")
    try:
        output_path = 'map_with_latlon_coordinates.png'

        fig, ax = map_loader.visualize_map_with_latlon(
            lane_ids=None,  # 绘制所有车道
            color='steelblue',
            linewidth=0.8,
            alpha=0.6,
            figsize=(16, 16),
            save_path=output_path,
            show=False,
            title='Tongji University HD Map - Lane Centerlines'
        )

        if fig is not None:
            print(f"  [OK] 地图已保存到: {output_path}")
            print(f"  地图坐标轴显示为经纬度（度）")
            print(f"  横轴: 经度 (Longitude)")
            print(f"  纵轴: 纬度 (Latitude)")
        else:
            print(f"  [ERROR] 可视化失败")
            return False

    except Exception as e:
        print(f"  [ERROR] 可视化错误: {e}")
        import traceback
        traceback.print_exc()
        return False

    # 3. 可视化地图的一部分（选择性绘制）
    print("\n[步骤3] 生成局部地图可视化（仅部分车道）")
    try:
        # 选择前100条车道进行绘制
        all_lane_ids = map_loader.get_all_lane_ids()
        selected_lanes = all_lane_ids[:100]

        output_path = 'map_partial_with_latlon.png'

        fig, ax = map_loader.visualize_map_with_latlon(
            lane_ids=selected_lanes,
            color='darkorange',
            linewidth=1.2,
            alpha=0.7,
            figsize=(14, 14),
            save_path=output_path,
            show=False,
            title=f'Partial Map - First {len(selected_lanes)} Lanes'
        )

        if fig is not None:
            print(f"  [OK] 局部地图已保存到: {output_path}")
            print(f"  绘制了 {len(selected_lanes)} 条车道")
        else:
            print(f"  [ERROR] 局部可视化失败")

    except Exception as e:
        print(f"  [WARN] 局部可视化错误: {e}")

    print("\n" + "=" * 70)
    print("地图可视化完成！")
    print("=" * 70)
    print("\n使用说明:")
    print("  - 生成的图片坐标轴显示的是经纬度（度）")
    print("  - 横轴（X轴）表示经度 (Longitude)")
    print("  - 纵轴（Y轴）表示纬度 (Latitude)")
    print("  - 网格线对应经纬度刻度")
    print("  - 车道中心线绘制在对应的经纬度位置上")
    print()

    return True


if __name__ == '__main__':
    success = main()
    sys.exit(0 if success else 1)
