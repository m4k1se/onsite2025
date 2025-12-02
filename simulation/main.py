#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
自动驾驶规划控制仿真主程序

在高精地图中指定起点和终点，调用IDM算法进行仿真并可视化。

使用方法:
    python main.py --start_lon 121.501 --start_lat 31.291 --end_lon 121.502 --end_lat 31.292
"""

import sys
import os
import argparse
import numpy as np

# 添加项目根目录到路径
project_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, project_root)

from simulation.utils.map_loader import MapLoader
from simulation.utils.observation_builder import ObservationBuilder
from simulation.utils.visualizer import Visualizer
from simulation.utils.metrics_calculator import MetricsCalculator
from simulation.scenarios.map_based_scenario import MapBasedScenario
from simulation.core.base_simulator import BaseSimulator

# 导入IDM规划器
from planner.IDM.idm import IDM


def parse_args():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(
        description='自动驾驶规划控制仿真程序',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )

    # 地图参数
    parser.add_argument('--map_path', type=str,
                       default='data/all_map_data_dict_tongji.pkl',
                       help='高精地图pkl文件路径')
    parser.add_argument('--zone_num', type=int, default=51,
                       help='UTM区域编号（上海=51, 北京=50）')

    # 起点终点
    parser.add_argument('--start_lon', type=float, required=True,
                       help='起点经度')
    parser.add_argument('--start_lat', type=float, required=True,
                       help='起点纬度')
    parser.add_argument('--end_lon', type=float, required=True,
                       help='终点经度')
    parser.add_argument('--end_lat', type=float, required=True,
                       help='终点纬度')

    # 仿真参数
    parser.add_argument('--reference_speed', type=float, default=10.0,
                       help='参考速度 (m/s)')
    parser.add_argument('--dt', type=float, default=0.05,
                       help='仿真时间步长 (s)')
    parser.add_argument('--max_steps', type=int, default=10000,
                       help='最大仿真步数')

    # 输出参数
    parser.add_argument('--output_dir', type=str, default='results',
                       help='结果输出目录')
    parser.add_argument('--save_trajectory', action='store_true',
                       help='保存轨迹数据到npy文件')

    return parser.parse_args()


def main():
    """主函数"""
    print("=" * 70)
    print("自动驾驶规划控制仿真系统")
    print("=" * 70)

    # 1. 解析参数
    args = parse_args()
    print(f"\n[步骤1] 加载配置")
    print(f"  地图文件: {args.map_path}")
    print(f"  起点: ({args.start_lon:.6f}, {args.start_lat:.6f})")
    print(f"  终点: ({args.end_lon:.6f}, {args.end_lat:.6f})")
    print(f"  参考速度: {args.reference_speed} m/s")

    # 创建输出目录
    os.makedirs(args.output_dir, exist_ok=True)

    # 2. 加载高精地图
    print(f"\n[步骤2] 加载高精地图")
    try:
        map_loader = MapLoader(
            map_pkl_path=args.map_path,
            zone_num=args.zone_num
        )
        print(f"  [OK] {map_loader}")
    except Exception as e:
        print(f"  [ERROR] 地图加载失败: {e}")
        return 1

    # 3. 创建场景
    print(f"\n[步骤3] 创建基于地图的场景")
    try:
        scenario = MapBasedScenario(
            map_loader=map_loader,
            start_lon=args.start_lon,
            start_lat=args.start_lat,
            end_lon=args.end_lon,
            end_lat=args.end_lat,
            reference_speed=args.reference_speed,
            name="MapBasedSimulation"
        )
        print(f"  [OK] {scenario}")

        # 验证场景
        is_valid, error_msg = scenario.validate()
        if not is_valid:
            print(f"  [ERROR] 场景验证失败: {error_msg}")
            return 1

    except Exception as e:
        print(f"  [ERROR] 场景创建失败: {e}")
        import traceback
        traceback.print_exc()
        return 1

    # 4. 创建IDM规划器
    print(f"\n[步骤4] 创建IDM规划控制器")
    try:
        planner = IDM(zone_num=args.zone_num)
        print(f"  [OK] IDM规划器创建成功")
    except Exception as e:
        print(f"  [ERROR] 规划器创建失败: {e}")
        import traceback
        traceback.print_exc()
        return 1

    # 5. 创建观测构建器
    print(f"\n[步骤5] 创建观测构建器")
    obs_builder = ObservationBuilder(dt=args.dt)
    print(f"  [OK] 观测构建器创建成功")

    # 6. 创建仿真器
    print(f"\n[步骤6] 创建仿真器")
    simulator = BaseSimulator(dt=args.dt, max_steps=args.max_steps)
    print(f"  [OK] 仿真器创建成功")

    # 7. 初始化并运行仿真
    print(f"\n[步骤7] 运行仿真")
    try:
        simulator.reset(scenario, planner, obs_builder)
        result = simulator.run(verbose=True)
    except Exception as e:
        print(f"  [ERROR] 仿真运行失败: {e}")
        import traceback
        traceback.print_exc()
        return 1

    # 8. 计算性能指标
    print(f"\n[步骤8] 计算性能指标")
    try:
        history_data = result['history'].to_numpy()
        calculator = MetricsCalculator()
        metrics = calculator.calculate_all(history_data, scenario)
        calculator.print_metrics_report(metrics)

        # 保存指标到文件
        metrics_file = os.path.join(args.output_dir, 'metrics.txt')
        with open(metrics_file, 'w', encoding='utf-8') as f:
            f.write(f"仿真性能指标\n")
            f.write(f"=" * 70 + "\n\n")
            f.write(f"场景: {scenario}\n\n")
            f.write(f"综合评分: {metrics['overall_score']['total_score']:.1f}/100 ({metrics['overall_score']['grade']})\n")
            f.write(f"  - 跟踪精度: {metrics['overall_score']['tracking_score']:.1f}/40\n")
            f.write(f"  - 安全性: {metrics['overall_score']['safety_score']:.1f}/30\n")
            f.write(f"  - 舒适性: {metrics['overall_score']['comfort_score']:.1f}/20\n")
            f.write(f"  - 规划合理性: {metrics['overall_score']['planning_score']:.1f}/10\n")
        print(f"  [OK] 指标已保存到: {metrics_file}")

    except Exception as e:
        print(f"  [WARN] 指标计算失败: {e}")
        metrics = None

    # 9. 生成可视化
    print(f"\n[步骤9] 生成可视化结果")
    try:
        visualizer = Visualizer(figsize=(20, 12), dpi=150)

        # 完整结果图（6子图）
        result_path = os.path.join(args.output_dir, 'simulation_result.png')
        visualizer.plot_full_results(history_data, scenario, save_path=result_path, show=False)

        # 轨迹大图（带地图背景）
        trajectory_path = os.path.join(args.output_dir, 'trajectory.png')
        fig = visualizer.plot_trajectory_only(history_data, scenario, save_path=trajectory_path, show=False)

        # 在地图上绘制轨迹
        map_trajectory_path = os.path.join(args.output_dir, 'map_with_trajectory.png')
        plot_trajectory_on_map(map_loader, history_data, scenario, map_trajectory_path)

    except Exception as e:
        print(f"  [WARN] 可视化生成失败: {e}")
        import traceback
        traceback.print_exc()

    # 10. 保存轨迹数据
    if args.save_trajectory:
        print(f"\n[步骤10] 保存轨迹数据")
        trajectory_file = os.path.join(args.output_dir, 'trajectory_data.npy')
        np.save(trajectory_file, history_data)
        print(f"  [OK] 轨迹数据已保存到: {trajectory_file}")

    # 总结
    print("\n" + "=" * 70)
    print("仿真完成!")
    print("=" * 70)
    print(f"  成功: {result['success']}")
    print(f"  终止原因: {result['end_reason']}")
    print(f"  总时间: {result['total_time']:.2f} s")
    print(f"  结果保存在: {args.output_dir}/")
    if metrics:
        print(f"  综合得分: {metrics['overall_score']['total_score']:.1f}/100 ({metrics['overall_score']['grade']})")
    print("=" * 70)

    return 0 if result['success'] else 1


def plot_trajectory_on_map(map_loader, history_data, scenario, save_path):
    """
    在地图背景上绘制轨迹

    参数:
        map_loader: MapLoader对象
        history_data: 仿真历史数据
        scenario: 场景对象
        save_path: 保存路径
    """
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection

    fig, ax = plt.subplots(figsize=(16, 16))

    # 绘制地图车道（灰色背景）
    print("  绘制地图背景...")
    map_loader.visualize_lanes(ax, color='lightgray', linewidth=0.5, alpha=0.3)

    # 绘制参考轨迹（蓝色虚线）
    if hasattr(scenario, 'reference_trajectory') and scenario.reference_trajectory is not None:
        ref_traj = scenario.reference_trajectory
        ax.plot(ref_traj[:, 0], ref_traj[:, 1],
               'b--', linewidth=3, label='Reference Path', alpha=0.7, zorder=2)

    # 绘制实际轨迹（渐变颜色）
    print("  绘制实际轨迹...")
    points = np.array([history_data['x'], history_data['y']]).T.reshape(-1, 1, 2)
    segments = np.concatenate([points[:-1], points[1:]], axis=1)

    lc = LineCollection(segments, cmap='hot', linewidth=3)
    lc.set_array(history_data['time'])
    line = ax.add_collection(lc)

    # 标记起点和终点
    ax.plot(history_data['x'][0], history_data['y'][0], 'go',
           markersize=15, label='Start', zorder=5,
           markeredgecolor='black', markeredgewidth=2)
    ax.plot(history_data['x'][-1], history_data['y'][-1], 'rs',
           markersize=15, label='End', zorder=5,
           markeredgecolor='black', markeredgewidth=2)

    # 每隔一段绘制车辆姿态
    step = max(1, len(history_data['x']) // 15)
    for i in range(0, len(history_data['x']), step):
        draw_vehicle_simple(ax, history_data['x'][i], history_data['y'][i],
                           history_data['yaw'][i])

    # 设置
    ax.set_xlabel('X (m)', fontsize=14)
    ax.set_ylabel('Y (m)', fontsize=14)
    ax.set_title('Trajectory on HD Map', fontsize=16, fontweight='bold')
    ax.legend(loc='best', fontsize=12)
    ax.grid(True, alpha=0.3)
    ax.axis('equal')

    # 颜色条
    cbar = plt.colorbar(line, ax=ax, pad=0.01)
    cbar.set_label('Time (s)', fontsize=12)

    plt.tight_layout()
    fig.savefig(save_path, dpi=150, bbox_inches='tight')
    print(f"  [OK] 地图轨迹图已保存到: {save_path}")
    plt.close(fig)


def draw_vehicle_simple(ax, x, y, yaw, length=5.0, width=2.0):
    """简单绘制车辆示意图"""
    import matplotlib.patches as mpatches

    cos_yaw = np.cos(yaw)
    sin_yaw = np.sin(yaw)

    corners = np.array([
        [-width/2, 0],
        [width/2, 0],
        [width/2, length],
        [-width/2, length],
    ])

    rotation_matrix = np.array([[cos_yaw, -sin_yaw],
                               [sin_yaw, cos_yaw]])
    rotated_corners = corners @ rotation_matrix.T
    rotated_corners[:, 0] += x
    rotated_corners[:, 1] += y

    vehicle_patch = mpatches.Polygon(
        rotated_corners,
        closed=True,
        edgecolor='darkblue',
        facecolor='skyblue',
        alpha=0.6,
        linewidth=1,
        zorder=10
    )
    ax.add_patch(vehicle_patch)


if __name__ == '__main__':
    sys.exit(main())
