#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
快速测试MapBasedScenario

测试地图加载和场景创建流程
"""

import sys
import os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from simulation.utils.map_loader import MapLoader
from simulation.scenarios.map_based_scenario import MapBasedScenario


def test_map_based_scenario():
    """测试基于地图的场景"""
    print("=" * 70)
    print("MapBasedScenario 快速测试")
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

    # 2. 获取一些示例坐标
    print("\n[步骤2] 查看地图中的车道信息")
    lane_ids = map_loader.get_all_lane_ids()
    print(f"  总车道数: {len(lane_ids)}")

    # 选择两条车道作为起点和终点
    if len(lane_ids) >= 2:
        start_lane_id = lane_ids[0]
        end_lane_id = lane_ids[min(10, len(lane_ids)-1)]

        start_centerline = map_loader.get_lane_centerline(start_lane_id)
        end_centerline = map_loader.get_lane_centerline(end_lane_id)

        if start_centerline is not None and end_centerline is not None:
            # 使用车道起点和终点作为场景起点终点
            start_x, start_y = start_centerline[0]
            end_x, end_y = end_centerline[-1]

            # 转换为经纬度
            from simulation.utils.coord_utils import convert_point_to_lonlat
            start_lon, start_lat = convert_point_to_lonlat(start_x, start_y, 51)
            end_lon, end_lat = convert_point_to_lonlat(end_x, end_y, 51)

            print(f"  起点车道: {start_lane_id}")
            print(f"  起点坐标: ({start_lon:.6f}, {start_lat:.6f})")
            print(f"  终点车道: {end_lane_id}")
            print(f"  终点坐标: ({end_lon:.6f}, {end_lat:.6f})")

            # 3. 创建场景
            print("\n[步骤3] 创建MapBasedScenario")
            try:
                scenario = MapBasedScenario(
                    map_loader=map_loader,
                    start_lon=start_lon,
                    start_lat=start_lat,
                    end_lon=end_lon,
                    end_lat=end_lat,
                    reference_speed=10.0,
                    name="TestScenario"
                )
                print(f"  [OK] {scenario}")

                # 验证
                is_valid, error_msg = scenario.validate()
                if is_valid:
                    print(f"  [OK] 场景验证通过")
                else:
                    print(f"  [WARN] 场景验证失败: {error_msg}")

                # 4. 可视化场景
                print("\n[步骤4] 可视化场景")
                try:
                    import matplotlib.pyplot as plt

                    fig, ax = plt.subplots(figsize=(14, 14))

                    # 绘制地图
                    map_loader.visualize_lanes(ax, color='lightgray',
                                             linewidth=0.5, alpha=0.4)

                    # 绘制参考轨迹
                    ref_traj = scenario.reference_trajectory
                    ax.plot(ref_traj[:, 0], ref_traj[:, 1],
                           'b-', linewidth=3, label='Reference Trajectory')

                    # 标记起点终点
                    ax.plot(ref_traj[0, 0], ref_traj[0, 1],
                           'go', markersize=15, label='Start',
                           markeredgecolor='black', markeredgewidth=2)
                    ax.plot(ref_traj[-1, 0], ref_traj[-1, 1],
                           'rs', markersize=15, label='End',
                           markeredgecolor='black', markeredgewidth=2)

                    ax.set_xlabel('X (m)', fontsize=12)
                    ax.set_ylabel('Y (m)', fontsize=12)
                    ax.set_title('MapBasedScenario Test', fontsize=14, fontweight='bold')
                    ax.legend(fontsize=11)
                    ax.grid(True, alpha=0.3)
                    ax.axis('equal')

                    plt.tight_layout()
                    output_path = 'test_map_based_scenario.png'
                    plt.savefig(output_path, dpi=150, bbox_inches='tight')
                    print(f"  [OK] 场景可视化已保存到: {output_path}")
                    plt.close(fig)

                except Exception as e:
                    print(f"  [WARN] 可视化失败: {e}")

                return True

            except Exception as e:
                print(f"  [ERROR] 场景创建失败: {e}")
                import traceback
                traceback.print_exc()
                return False

    print("\n" + "=" * 70)
    print("测试完成！")
    print("=" * 70)
    return True


if __name__ == '__main__':
    success = test_map_based_scenario()
    sys.exit(0 if success else 1)
