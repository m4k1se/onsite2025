#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
仿真结果可视化工具

提供静态图表和动画生成功能，用于分析仿真结果。
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import matplotlib.patches as mpatches
from typing import Optional


class Visualizer:
    """
    仿真结果可视化器

    功能：
    - 生成多子图布局的完整仿真结果图表
    - 支持轨迹、速度、误差、控制量的可视化
    - 支持保存高分辨率图片
    """

    def __init__(self, figsize=(18, 10), dpi=150):
        """
        初始化可视化器

        参数:
            figsize (tuple): 图像尺寸 (宽, 高) 英寸
            dpi (int): 图像分辨率
        """
        self.figsize = figsize
        self.dpi = dpi

        # 颜色方案
        self.colors = {
            'reference': '#3498db',      # 蓝色 - 参考轨迹
            'actual': '#e74c3c',         # 红色 - 实际轨迹
            'start': '#27ae60',          # 绿色 - 起点
            'end': '#c0392b',            # 深红 - 终点
            'error': '#e67e22',          # 橙色 - 误差
            'control': '#9b59b6',        # 紫色 - 控制量
            'vehicle': '#34495e',        # 深灰 - 车辆
        }

    def plot_full_results(self, history_data, scenario=None,
                         save_path=None, show=False):
        """
        绘制完整的仿真结果（6子图布局）

        参数:
            history_data (dict): 仿真历史数据（numpy格式）
            scenario: 场景对象（可选，用于绘制参考轨迹）
            save_path (str): 保存路径（可选）
            show (bool): 是否显示图像

        返回:
            matplotlib.figure.Figure: 图像对象
        """
        fig, axes = plt.subplots(2, 3, figsize=self.figsize)
        fig.suptitle('Simulation Results', fontsize=16, fontweight='bold')

        # 子图1: 轨迹对比
        self._plot_trajectory(axes[0, 0], history_data, scenario)

        # 子图2: 速度曲线
        self._plot_velocity(axes[0, 1], history_data)

        # 子图3: 横向误差
        self._plot_lateral_error(axes[0, 2], history_data)

        # 子图4: 航向误差
        self._plot_heading_error(axes[1, 0], history_data)

        # 子图5: 加速度
        self._plot_acceleration(axes[1, 1], history_data)

        # 子图6: 转角
        self._plot_steering(axes[1, 2], history_data)

        plt.tight_layout()

        # 保存图片
        if save_path:
            fig.savefig(save_path, dpi=self.dpi, bbox_inches='tight')
            print(f"  [OK] 结果图表已保存到: {save_path}")

        # 显示图像
        if show:
            plt.show()

        return fig

    def _plot_trajectory(self, ax, data, scenario):
        """绘制轨迹对比子图"""
        # 绘制参考轨迹
        if scenario is not None and hasattr(scenario, 'reference_trajectory'):
            ref_traj = scenario.reference_trajectory
            ax.plot(ref_traj[:, 0], ref_traj[:, 1],
                   color=self.colors['reference'], linestyle='--',
                   linewidth=2.5, label='Reference', alpha=0.7, zorder=1)
        else:
            ax.plot(data['ref_x'], data['ref_y'],
                   color=self.colors['reference'], linestyle='--',
                   linewidth=2.5, label='Reference', alpha=0.7, zorder=1)

        # 绘制实际轨迹（用颜色表示时间）
        points = np.array([data['x'], data['y']]).T.reshape(-1, 1, 2)
        segments = np.concatenate([points[:-1], points[1:]], axis=1)

        from matplotlib.collections import LineCollection
        lc = LineCollection(segments, cmap='Reds', linewidth=2)
        lc.set_array(data['time'])
        line = ax.add_collection(lc)

        # 标记起点和终点
        ax.plot(data['x'][0], data['y'][0], 'o',
               color=self.colors['start'], markersize=12,
               label='Start', zorder=5)
        ax.plot(data['x'][-1], data['y'][-1], 's',
               color=self.colors['end'], markersize=12,
               label='End', zorder=5)

        # 绘制车辆（最后位置）
        self._draw_vehicle(ax, data['x'][-1], data['y'][-1],
                          data['yaw'][-1], length=5.0, width=2.0)

        ax.set_xlabel('X (m)', fontsize=11)
        ax.set_ylabel('Y (m)', fontsize=11)
        ax.set_title('Trajectory Comparison', fontsize=12, fontweight='bold')
        ax.legend(loc='best', fontsize=9)
        ax.grid(True, alpha=0.3, linestyle='--')
        ax.axis('equal')

        # 添加颜色条
        cbar = plt.colorbar(line, ax=ax, pad=0.02)
        cbar.set_label('Time (s)', fontsize=9)

    def _plot_velocity(self, ax, data):
        """绘制速度曲线子图"""
        ax.plot(data['time'], data['ref_v'],
               color=self.colors['reference'], linestyle='--',
               linewidth=2.5, label='Reference', alpha=0.7)
        ax.plot(data['time'], data['v'],
               color=self.colors['actual'], linewidth=2,
               label='Actual')

        ax.set_xlabel('Time (s)', fontsize=11)
        ax.set_ylabel('Velocity (m/s)', fontsize=11)
        ax.set_title('Velocity Profile', fontsize=12, fontweight='bold')
        ax.legend(loc='best', fontsize=9)
        ax.grid(True, alpha=0.3, linestyle='--')

        # 添加统计信息
        v_error_mean = np.mean(np.abs(data['velocity_error']))
        v_error_max = np.max(np.abs(data['velocity_error']))
        ax.text(0.02, 0.98,
               f'Error: Mean={v_error_mean:.2f} m/s, Max={v_error_max:.2f} m/s',
               transform=ax.transAxes, fontsize=9,
               verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

    def _plot_lateral_error(self, ax, data):
        """绘制横向误差子图"""
        ax.plot(data['time'], data['lateral_error'],
               color=self.colors['error'], linewidth=2)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3, linewidth=1)

        # 添加安全阈值线（±1m, ±2m）
        ax.axhline(y=1.0, color='orange', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=-1.0, color='orange', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=2.0, color='red', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=-2.0, color='red', linestyle=':', alpha=0.5, linewidth=1)

        ax.set_xlabel('Time (s)', fontsize=11)
        ax.set_ylabel('Lateral Error (m)', fontsize=11)
        ax.set_title('Lateral Tracking Error', fontsize=12, fontweight='bold')
        ax.grid(True, alpha=0.3, linestyle='--')

        # 统计信息
        lat_error_rms = np.sqrt(np.mean(data['lateral_error']**2))
        lat_error_max = np.max(np.abs(data['lateral_error']))
        ax.text(0.02, 0.98,
               f'RMS={lat_error_rms:.3f} m, Max={lat_error_max:.3f} m',
               transform=ax.transAxes, fontsize=9,
               verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

    def _plot_heading_error(self, ax, data):
        """绘制航向误差子图"""
        heading_error_deg = np.degrees(data['heading_error'])
        ax.plot(data['time'], heading_error_deg,
               color=self.colors['error'], linewidth=2)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3, linewidth=1)

        # 添加阈值线
        ax.axhline(y=5.0, color='orange', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=-5.0, color='orange', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=10.0, color='red', linestyle=':', alpha=0.5, linewidth=1)
        ax.axhline(y=-10.0, color='red', linestyle=':', alpha=0.5, linewidth=1)

        ax.set_xlabel('Time (s)', fontsize=11)
        ax.set_ylabel('Heading Error (deg)', fontsize=11)
        ax.set_title('Heading Error', fontsize=12, fontweight='bold')
        ax.grid(True, alpha=0.3, linestyle='--')

        # 统计信息
        heading_error_rms = np.sqrt(np.mean(data['heading_error']**2))
        heading_error_max = np.max(np.abs(data['heading_error']))
        ax.text(0.02, 0.98,
               f'RMS={np.degrees(heading_error_rms):.2f} deg, Max={np.degrees(heading_error_max):.2f} deg',
               transform=ax.transAxes, fontsize=9,
               verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

    def _plot_acceleration(self, ax, data):
        """绘制加速度子图"""
        ax.plot(data['time'], data['a'],
               color=self.colors['control'], linewidth=2)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3, linewidth=1)

        # 添加舒适性阈值线
        ax.axhline(y=2.0, color='orange', linestyle=':', alpha=0.5,
                  linewidth=1, label='Comfort limit')
        ax.axhline(y=-2.0, color='orange', linestyle=':', alpha=0.5, linewidth=1)

        ax.set_xlabel('Time (s)', fontsize=11)
        ax.set_ylabel('Acceleration (m/s²)', fontsize=11)
        ax.set_title('Longitudinal Acceleration', fontsize=12, fontweight='bold')
        ax.grid(True, alpha=0.3, linestyle='--')

        # 统计信息
        a_mean = np.mean(data['a'])
        a_max = np.max(data['a'])
        a_min = np.min(data['a'])
        ax.text(0.02, 0.98,
               f'Mean={a_mean:.2f}, Max={a_max:.2f}, Min={a_min:.2f} m/s²',
               transform=ax.transAxes, fontsize=9,
               verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

    def _plot_steering(self, ax, data):
        """绘制转角子图"""
        steering_deg = np.degrees(data['delta'])
        ax.plot(data['time'], steering_deg,
               color=self.colors['control'], linewidth=2)
        ax.axhline(y=0, color='k', linestyle='--', alpha=0.3, linewidth=1)

        # 添加物理限制线（±35度）
        ax.axhline(y=35, color='red', linestyle=':', alpha=0.5,
                  linewidth=1, label='Physical limit')
        ax.axhline(y=-35, color='red', linestyle=':', alpha=0.5, linewidth=1)

        ax.set_xlabel('Time (s)', fontsize=11)
        ax.set_ylabel('Steering Angle (deg)', fontsize=11)
        ax.set_title('Front Wheel Steering', fontsize=12, fontweight='bold')
        ax.grid(True, alpha=0.3, linestyle='--')

        # 统计信息
        delta_mean = np.mean(np.abs(steering_deg))
        delta_max = np.max(np.abs(steering_deg))
        ax.text(0.02, 0.98,
               f'Mean(abs)={delta_mean:.2f} deg, Max(abs)={delta_max:.2f} deg',
               transform=ax.transAxes, fontsize=9,
               verticalalignment='top',
               bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))

    def _draw_vehicle(self, ax, x, y, yaw, length=5.0, width=2.0):
        """
        在图上绘制车辆示意图

        参数:
            ax: matplotlib轴对象
            x, y: 车辆位置
            yaw: 车辆航向角 (rad)
            length: 车辆长度 (m)
            width: 车辆宽度 (m)
        """
        # 车辆矩形（中心在后轴）
        cos_yaw = np.cos(yaw)
        sin_yaw = np.sin(yaw)

        # 车辆四个角点（相对于后轴中心）
        corners = np.array([
            [-width/2, 0],           # 左后
            [width/2, 0],            # 右后
            [width/2, length],       # 右前
            [-width/2, length],      # 左前
        ])

        # 旋转并平移
        rotation_matrix = np.array([[cos_yaw, -sin_yaw],
                                   [sin_yaw, cos_yaw]])
        rotated_corners = corners @ rotation_matrix.T
        rotated_corners[:, 0] += x
        rotated_corners[:, 1] += y

        # 绘制车辆
        vehicle_patch = mpatches.Polygon(
            rotated_corners,
            closed=True,
            edgecolor=self.colors['vehicle'],
            facecolor=self.colors['vehicle'],
            alpha=0.6,
            linewidth=2,
            zorder=10
        )
        ax.add_patch(vehicle_patch)

        # 绘制航向指示箭头
        arrow_length = length * 0.5
        ax.arrow(x, y,
                arrow_length * cos_yaw,
                arrow_length * sin_yaw,
                head_width=width*0.4, head_length=width*0.6,
                fc='yellow', ec='black', linewidth=1.5,
                alpha=0.8, zorder=11)

    def plot_trajectory_only(self, history_data, scenario=None,
                            save_path=None, show=False):
        """
        仅绘制轨迹图（大图）

        参数:
            history_data (dict): 仿真历史数据
            scenario: 场景对象
            save_path (str): 保存路径
            show (bool): 是否显示

        返回:
            matplotlib.figure.Figure: 图像对象
        """
        fig, ax = plt.subplots(figsize=(12, 10))

        # 绘制参考轨迹
        if scenario is not None and hasattr(scenario, 'reference_trajectory'):
            ref_traj = scenario.reference_trajectory
            ax.plot(ref_traj[:, 0], ref_traj[:, 1],
                   color=self.colors['reference'], linestyle='--',
                   linewidth=3, label='Reference Trajectory', alpha=0.7)

        # 绘制实际轨迹（渐变颜色）
        points = np.array([history_data['x'], history_data['y']]).T.reshape(-1, 1, 2)
        segments = np.concatenate([points[:-1], points[1:]], axis=1)

        from matplotlib.collections import LineCollection
        lc = LineCollection(segments, cmap='coolwarm', linewidth=3)
        lc.set_array(history_data['time'])
        line = ax.add_collection(lc)

        # 标记关键点
        ax.plot(history_data['x'][0], history_data['y'][0], 'o',
               color=self.colors['start'], markersize=15,
               label='Start', zorder=5, markeredgecolor='black', markeredgewidth=2)
        ax.plot(history_data['x'][-1], history_data['y'][-1], 's',
               color=self.colors['end'], markersize=15,
               label='End', zorder=5, markeredgecolor='black', markeredgewidth=2)

        # 每隔一段绘制车辆姿态
        step = max(1, len(history_data['x']) // 10)
        for i in range(0, len(history_data['x']), step):
            self._draw_vehicle(ax, history_data['x'][i], history_data['y'][i],
                             history_data['yaw'][i], length=5.0, width=2.0)

        ax.set_xlabel('X (m)', fontsize=14)
        ax.set_ylabel('Y (m)', fontsize=14)
        ax.set_title('Vehicle Trajectory', fontsize=16, fontweight='bold')
        ax.legend(loc='best', fontsize=12)
        ax.grid(True, alpha=0.3, linestyle='--')
        ax.axis('equal')

        # 颜色条
        cbar = plt.colorbar(line, ax=ax, pad=0.02)
        cbar.set_label('Time (s)', fontsize=12)

        plt.tight_layout()

        if save_path:
            fig.savefig(save_path, dpi=self.dpi, bbox_inches='tight')
            print(f"  [OK] 轨迹图已保存到: {save_path}")

        if show:
            plt.show()

        return fig


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("Visualizer 单元测试")
    print("=" * 60)

    # 生成测试数据
    print("\n[测试1] 生成测试数据")
    t = np.linspace(0, 10, 200)
    test_data = {
        'time': t,
        'x': 10 * t,
        'y': 2 * np.sin(0.5 * t),
        'yaw': 0.5 * np.cos(0.5 * t),
        'v': 10 + np.sin(t),
        'a': 0.5 * np.cos(t),
        'delta': 0.1 * np.sin(t),
        'ref_x': 10 * t,
        'ref_y': np.zeros_like(t),
        'ref_yaw': np.zeros_like(t),
        'ref_v': 10 * np.ones_like(t),
        'lateral_error': 2 * np.sin(0.5 * t),
        'heading_error': 0.1 * np.cos(0.5 * t),
        'velocity_error': np.sin(t),
    }
    print("  [OK] 测试数据生成成功")

    # 测试2: 创建可视化器
    print("\n[测试2] 创建可视化器")
    visualizer = Visualizer(figsize=(18, 10), dpi=150)
    print(f"  [OK] 可视化器创建成功")

    # 测试3: 绘制完整结果
    print("\n[测试3] 绘制完整结果图表")
    import os
    output_path = os.path.join(os.path.dirname(__file__), '..', '..', 'test_visualizer_full.png')
    fig = visualizer.plot_full_results(test_data, save_path=output_path, show=False)
    print("  [OK] 完整结果图表生成成功")
    plt.close(fig)

    # 测试4: 仅绘制轨迹
    print("\n[测试4] 绘制轨迹图")
    output_path = os.path.join(os.path.dirname(__file__), '..', '..', 'test_visualizer_trajectory.png')
    fig = visualizer.plot_trajectory_only(test_data, save_path=output_path, show=False)
    print("  [OK] 轨迹图生成成功")
    plt.close(fig)

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
