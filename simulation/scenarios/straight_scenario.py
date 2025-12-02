#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
直道跟踪场景

生成简单的直线参考轨迹，用于验证纵向和横向控制算法。
"""

import numpy as np
import math

# 处理相对导入
try:
    from .base_scenario import BaseScenario
except ImportError:
    from base_scenario import BaseScenario


class StraightScenario(BaseScenario):
    """
    直道跟踪场景

    生成一条直线参考轨迹，用于测试：
    - 纵向控制（速度跟踪）
    - 横向控制（轨迹跟踪）
    - 稳定性和舒适性

    场景参数：
    - 直道长度
    - 参考速度
    - 航向角
    - 采样间距
    """

    def __init__(self,
                 start_x=0.0,
                 start_y=0.0,
                 length=200.0,
                 heading=0.0,
                 reference_speed=15.0,
                 sampling_distance=1.0,
                 name="StraightScenario"):
        """
        初始化直道场景

        参数:
            start_x (float): 起点 x 坐标 (m)
            start_y (float): 起点 y 坐标 (m)
            length (float): 直道长度 (m)
            heading (float): 直道航向角 (rad)
            reference_speed (float): 参考速度 (m/s)
            sampling_distance (float): 轨迹点采样间距 (m)
            name (str): 场景名称
        """
        super().__init__(name=name)

        # 场景参数
        self.length = length
        self.heading = heading
        self.reference_speed = reference_speed
        self.sampling_distance = sampling_distance

        # 设置初始状态
        self.start_x = start_x
        self.start_y = start_y
        self.start_yaw = heading
        self.start_v = 0.0  # 从静止开始

        # 速度限制
        self.max_speed = reference_speed * 1.2  # 允许超速20%
        self.min_speed = 0.0

        # 终止条件
        self.max_time = length / reference_speed * 2.0  # 2倍理论时间
        self.goal_tolerance = 2.0

        # 生成参考轨迹
        self.generate_reference_trajectory()

    def generate_reference_trajectory(self):
        """
        生成直线参考轨迹

        返回:
            numpy.ndarray: 参考轨迹 (N, 4)
                每行: [x, y, yaw, v_ref]
        """
        # 计算轨迹点数量
        num_points = int(self.length / self.sampling_distance) + 1

        # 生成沿直线的点
        s = np.linspace(0, self.length, num_points)  # 弧长参数

        # 计算 x, y 坐标
        x = self.start_x + s * math.cos(self.heading)
        y = self.start_y + s * math.sin(self.heading)

        # 航向角恒定
        yaw = np.full(num_points, self.heading)

        # 参考速度（末端降速以便停车）
        v_ref = np.full(num_points, self.reference_speed)

        # 末端10米开始减速到0
        decel_zone = 10.0  # 减速区长度
        decel_start_idx = max(0, num_points - int(decel_zone / self.sampling_distance))
        if decel_start_idx < num_points:
            # 线性减速到0
            v_ref[decel_start_idx:] = np.linspace(
                self.reference_speed,
                0.0,
                num_points - decel_start_idx
            )

        # 组合成轨迹数组
        self.reference_trajectory = np.column_stack([x, y, yaw, v_ref])

        return self.reference_trajectory

    def get_reference_speed_at_position(self, x, y):
        """
        获取指定位置的参考速度

        参数:
            x (float): x 坐标
            y (float): y 坐标

        返回:
            float: 参考速度 (m/s)
        """
        if self.reference_trajectory is None:
            return self.reference_speed

        # 找到最近的轨迹点
        distances = np.sqrt(
            (self.reference_trajectory[:, 0] - x)**2 +
            (self.reference_trajectory[:, 1] - y)**2
        )
        nearest_idx = np.argmin(distances)

        return self.reference_trajectory[nearest_idx, 3]

    def __repr__(self):
        """字符串表示"""
        return (f"StraightScenario(name='{self.name}', "
                f"start=({self.start_x:.1f}, {self.start_y:.1f}), "
                f"length={self.length:.1f}m, heading={math.degrees(self.heading):.1f}°, "
                f"v_ref={self.reference_speed:.1f}m/s, "
                f"points={len(self.reference_trajectory)})")


class OffsetStraightScenario(StraightScenario):
    """
    带横向偏移的直道场景

    车辆起点相对于参考轨迹有横向偏移，用于测试横向控制的收敛性。
    """

    def __init__(self,
                 lateral_offset=2.0,
                 yaw_offset=0.0,
                 **kwargs):
        """
        初始化带偏移的直道场景

        参数:
            lateral_offset (float): 横向偏移距离 (m)，正值表示左偏
            yaw_offset (float): 航向偏移角 (rad)
            **kwargs: 其他参数传递给StraightScenario
        """
        self.lateral_offset = lateral_offset
        self.yaw_offset = yaw_offset

        # 先调用父类初始化（会设置start_x, start_y等）
        super().__init__(**kwargs)

        # 根据偏移调整起点位置
        # 横向偏移方向垂直于直道方向
        offset_angle = self.heading + math.pi / 2  # 垂直方向
        self.start_x += lateral_offset * math.cos(offset_angle)
        self.start_y += lateral_offset * math.sin(offset_angle)

        # 航向偏移
        self.start_yaw = self.heading + yaw_offset

    def __repr__(self):
        """字符串表示"""
        return (f"OffsetStraightScenario(name='{self.name}', "
                f"lateral_offset={self.lateral_offset:.2f}m, "
                f"yaw_offset={math.degrees(self.yaw_offset):.1f}°, "
                f"length={self.length:.1f}m, v_ref={self.reference_speed:.1f}m/s)")


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("StraightScenario 单元测试")
    print("=" * 60)

    # 测试1：创建标准直道场景
    print("\n[测试1] 创建标准直道场景")
    scenario = StraightScenario(
        start_x=100.0,
        start_y=50.0,
        length=200.0,
        heading=math.radians(30),  # 30度
        reference_speed=15.0,
        sampling_distance=2.0
    )
    print(f"  [OK] {scenario}")

    # 验证场景
    is_valid, error_msg = scenario.validate()
    print(f"  场景有效性: {is_valid}")
    if not is_valid:
        print(f"  错误: {error_msg}")

    # 测试2：检查轨迹属性
    print("\n[测试2] 检查参考轨迹属性")
    traj = scenario.reference_trajectory
    print(f"  轨迹点数: {len(traj)}")
    print(f"  轨迹形状: {traj.shape}")
    print(f"  起点: x={traj[0, 0]:.2f}, y={traj[0, 1]:.2f}, "
          f"yaw={math.degrees(traj[0, 2]):.1f}°, v={traj[0, 3]:.2f}m/s")
    print(f"  终点: x={traj[-1, 0]:.2f}, y={traj[-1, 1]:.2f}, "
          f"yaw={math.degrees(traj[-1, 2]):.1f}°, v={traj[-1, 3]:.2f}m/s")

    # 验证直线性质
    actual_length = np.sqrt(
        (traj[-1, 0] - traj[0, 0])**2 +
        (traj[-1, 1] - traj[0, 1])**2
    )
    print(f"  实际长度: {actual_length:.2f}m (期望: {scenario.length:.2f}m)")

    # 测试3：初始状态
    print("\n[测试3] 获取初始状态")
    init_state = scenario.get_initial_state()
    print(f"  初始状态: {init_state}")

    # 测试4：目标检测
    print("\n[测试4] 目标到达判断")
    goal_x, goal_y = scenario.get_goal_position()
    print(f"  目标位置: ({goal_x:.2f}, {goal_y:.2f})")

    # 测试未到达
    is_reached = scenario.is_goal_reached(100.0, 50.0)
    print(f"  起点位置是否到达目标: {is_reached}")

    # 测试到达
    is_reached = scenario.is_goal_reached(goal_x, goal_y)
    print(f"  目标位置是否到达目标: {is_reached}")

    # 测试5：参考速度查询
    print("\n[测试5] 参考速度查询")
    # 起点速度
    v_start = scenario.get_reference_speed_at_position(traj[0, 0], traj[0, 1])
    print(f"  起点参考速度: {v_start:.2f} m/s")

    # 中点速度
    mid_idx = len(traj) // 2
    v_mid = scenario.get_reference_speed_at_position(traj[mid_idx, 0], traj[mid_idx, 1])
    print(f"  中点参考速度: {v_mid:.2f} m/s")

    # 终点速度
    v_end = scenario.get_reference_speed_at_position(traj[-1, 0], traj[-1, 1])
    print(f"  终点参考速度: {v_end:.2f} m/s")

    # 测试6：带偏移的场景
    print("\n[测试6] 创建带横向偏移的直道场景")
    offset_scenario = OffsetStraightScenario(
        start_x=0.0,
        start_y=0.0,
        length=150.0,
        heading=0.0,
        reference_speed=12.0,
        lateral_offset=3.0,  # 左偏3米
        yaw_offset=math.radians(5)  # 航向偏5度
    )
    print(f"  [OK] {offset_scenario}")

    init_state = offset_scenario.get_initial_state()
    print(f"  初始位置: ({init_state['x']:.2f}, {init_state['y']:.2f})")
    print(f"  初始航向: {math.degrees(init_state['yaw']):.1f}°")

    ref_traj = offset_scenario.reference_trajectory
    print(f"  参考轨迹起点: ({ref_traj[0, 0]:.2f}, {ref_traj[0, 1]:.2f})")
    print(f"  横向偏差: {init_state['y'] - ref_traj[0, 1]:.2f}m")

    # 测试7：可视化（需要matplotlib）
    print("\n[测试7] 可视化场景")
    try:
        import matplotlib.pyplot as plt

        fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))

        # 左图：轨迹路径
        ax1.plot(traj[:, 0], traj[:, 1], 'b-', linewidth=2, label='参考轨迹')
        ax1.plot(traj[0, 0], traj[0, 1], 'go', markersize=10, label='起点')
        ax1.plot(traj[-1, 0], traj[-1, 1], 'ro', markersize=10, label='终点')
        ax1.set_xlabel('X (m)', fontsize=12)
        ax1.set_ylabel('Y (m)', fontsize=12)
        ax1.set_title('直道场景 - 轨迹路径', fontsize=14)
        ax1.grid(True, alpha=0.3)
        ax1.legend()
        ax1.axis('equal')

        # 右图：速度曲线
        s = np.arange(len(traj)) * scenario.sampling_distance
        ax2.plot(s, traj[:, 3], 'r-', linewidth=2)
        ax2.set_xlabel('路程 (m)', fontsize=12)
        ax2.set_ylabel('参考速度 (m/s)', fontsize=12)
        ax2.set_title('直道场景 - 速度曲线', fontsize=14)
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()

        # 保存图片
        import os
        current_dir = os.path.dirname(os.path.abspath(__file__))
        project_root = os.path.dirname(os.path.dirname(current_dir))
        output_path = os.path.join(project_root, 'test_straight_scenario.png')
        plt.savefig(output_path, dpi=150, bbox_inches='tight')
        print(f"  [OK] 场景可视化已保存到: {output_path}")

    except ImportError:
        print("  [WARN] matplotlib未安装，跳过可视化测试")
    except Exception as e:
        print(f"  [ERROR] 可视化错误: {e}")

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
