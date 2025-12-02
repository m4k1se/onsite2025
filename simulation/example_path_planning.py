#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
全局路径规划示例

演示如何使用GlobalPathPlanner在高精地图上规划路径并可视化
"""

import sys
import os

# 添加项目根目录到路径
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from simulation.utils.map_loader import MapLoader
from simulation.utils.path_planner import GlobalPathPlanner


def main():
    """主函数"""
    print("=" * 70)
    print("Global Path Planning Example")
    print("=" * 70)

    # 1. 加载地图
    print("\n[Step 1] Load Map")
    try:
        map_loader = MapLoader(
            map_pkl_path='data/all_map_data_dict_tongji.pkl',
            zone_num=51
        )
        print(f"  [OK] {map_loader}")
    except Exception as e:
        print(f"  [ERROR] Map loading failed: {e}")
        return False

    # 2. 创建路径规划器
    print("\n[Step 2] Create Path Planner")
    planner = GlobalPathPlanner(map_loader)
    print(f"  [OK] GlobalPathPlanner created")

    # 3. 规划路径 - 示例1：连通路径测试
    print("\n[Example 1] Connected Path Test")
    print("-" * 70)

    # 使用确认连通的车道坐标
    start_lon1, start_lat1 = 121.209907, 31.292711
    end_lon1, end_lat1 = 121.209377, 31.292517

    result1 = planner.plan_path(
        start_lon=start_lon1,
        start_lat=start_lat1,
        end_lon=end_lon1,
        end_lat=end_lat1,
        verbose=True
    )

    if result1 and result1['success']:
        print("\n  Visualizing path...")
        planner.visualize_path(
            save_path='path_planning_example1.png',
            show=False,
            use_latlon=True
        )
        print(f"  [OK] Path visualization saved")
    else:
        print(f"  [ERROR] Path planning failed")

    # 4. 规划路径 - 示例2：相同的路径用UTM坐标显示
    print("\n[Example 2] Same Path with UTM Coordinates")
    print("-" * 70)

    # 使用相同的起点终点，但用UTM坐标显示
    start_lon2, start_lat2 = 121.209907, 31.292711
    end_lon2, end_lat2 = 121.209377, 31.292517

    result2 = planner.plan_path(
        start_lon=start_lon2,
        start_lat=start_lat2,
        end_lon=end_lon2,
        end_lat=end_lat2,
        verbose=True
    )

    if result2 and result2['success']:
        print("\n  Visualizing path with UTM coordinates...")
        planner.visualize_path(
            save_path='path_planning_example2_utm.png',
            show=False,
            use_latlon=False
        )
        print(f"  [OK] Path visualization (UTM) saved")
    else:
        print(f"  [ERROR] Path planning failed")

    # 5. 规划路径 - 示例3：自定义起点终点（用户可修改）
    print("\n[Example 3] Custom Start/End Points")
    print("-" * 70)
    print("  You can modify these coordinates to test different paths")

    # 默认使用相同的连通路径
    start_lon3, start_lat3 = 121.209907, 31.292711
    end_lon3, end_lat3 = 121.209377, 31.292517

    result3 = planner.plan_path(
        start_lon=start_lon3,
        start_lat=start_lat3,
        end_lon=end_lon3,
        end_lat=end_lat3,
        verbose=True
    )

    if result3 and result3['success']:
        print("\n  Visualizing path...")

        # 生成两个版本：经纬度坐标和UTM坐标
        planner.visualize_path(
            save_path='path_planning_example3_latlon.png',
            show=False,
            use_latlon=True
        )
        print(f"  [OK] Path visualization (lat/lon) saved")

        planner.visualize_path(
            save_path='path_planning_example3_utm.png',
            show=False,
            use_latlon=False
        )
        print(f"  [OK] Path visualization (UTM) saved")
    else:
        print(f"  [ERROR] Path planning failed")

    # 总结
    print("\n" + "=" * 70)
    print("Path Planning Examples Completed!")
    print("=" * 70)
    print("\nGenerated files:")
    print("  1. path_planning_example1.png - Short distance path")
    print("  2. path_planning_example2.png - Medium distance path")
    print("  3. path_planning_example3_latlon.png - Custom path (lat/lon)")
    print("  4. path_planning_example3_utm.png - Custom path (UTM)")
    print("\nAll paths are visualized on the HD map with:")
    print("  - Gray background lanes")
    print("  - Blue highlighted planned path")
    print("  - Green circle for start point")
    print("  - Red square for end point")
    print("  - Blue arrows showing direction")
    print()

    return True


if __name__ == '__main__':
    success = main()
    sys.exit(0 if success else 1)
