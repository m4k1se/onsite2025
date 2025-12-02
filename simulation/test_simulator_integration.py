#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
仿真器集成测试

使用简单的纯跟踪控制器测试完整仿真流程。
"""

import numpy as np
import math


# 简单的纯跟踪控制器（用于测试）
class SimplePurePursuitController:
    """
    简单的纯跟踪控制器

    用于测试仿真系统，不是完整的规划控制算法。
    """

    def __init__(self, lookahead_distance=5.0, kp_speed=1.0):
        """
        初始化控制器

        参数:
            lookahead_distance (float): 前瞻距离 (m)
            kp_speed (float): 速度控制比例系数
        """
        self.lookahead_distance = lookahead_distance
        self.kp_speed = kp_speed
        self.reference_trajectory = None
        self.L = 3.0  # 车辆轴距

    def init(self, scenario_info):
        """
        初始化（兼容规划器接口）

        参数:
            scenario_info: 场景信息（waypoints列表）
        """
        # scenario_info是waypoints列表: [[x, y, yaw, v, type], ...]
        self.reference_trajectory = np.array(scenario_info)
        print(f"  [SimplePurePursuit] 已加载参考轨迹: {len(self.reference_trajectory)} 个点")

    def act(self, observation):
        """
        计算控制量（兼容规划器接口）

        参数:
            observation: 观测对象

        返回:
            [acc, rotate]: 加速度和前轮转角
        """
        # 获取当前状态
        ego = observation.ego_info
        x, y, yaw, v = ego.x, ego.y, ego.yaw, ego.v

        # 1. 找到前瞻点
        current_pos = np.array([x, y])
        distances = np.sqrt(
            (self.reference_trajectory[:, 0] - x)**2 +
            (self.reference_trajectory[:, 1] - y)**2
        )

        # 找到最近点
        nearest_idx = np.argmin(distances)

        # 从最近点向前查找前瞻点
        lookahead_idx = nearest_idx
        for i in range(nearest_idx, len(self.reference_trajectory)):
            dist = np.sqrt(
                (self.reference_trajectory[i, 0] - x)**2 +
                (self.reference_trajectory[i, 1] - y)**2
            )
            if dist >= self.lookahead_distance:
                lookahead_idx = i
                break
        else:
            # 到达末端，使用最后一个点
            lookahead_idx = len(self.reference_trajectory) - 1

        # 前瞻点坐标
        lookahead_x = self.reference_trajectory[lookahead_idx, 0]
        lookahead_y = self.reference_trajectory[lookahead_idx, 1]

        # 2. 计算横向控制（Pure Pursuit）
        # 计算前瞻点在车辆坐标系中的位置
        dx = lookahead_x - x
        dy = lookahead_y - y

        # 转换到车辆坐标系
        local_x = dx * math.cos(yaw) + dy * math.sin(yaw)
        local_y = -dx * math.sin(yaw) + dy * math.cos(yaw)

        # 计算曲率和转角
        ld = math.sqrt(local_x**2 + local_y**2)
        if ld < 0.1:
            ld = 0.1  # 避免除零

        # Pure Pursuit公式
        alpha = math.atan2(local_y, local_x)
        delta = math.atan2(2.0 * self.L * math.sin(alpha), ld)

        # 限制转角
        delta = np.clip(delta, -0.6, 0.6)

        # 3. 计算纵向控制（简单P控制）
        target_v = self.reference_trajectory[nearest_idx, 3]
        v_error = target_v - v
        acc = self.kp_speed * v_error

        # 限制加速度
        acc = np.clip(acc, -3.0, 2.0)

        return [acc, delta]


def test_simulation():
    """测试完整仿真流程"""
    print("=" * 60)
    print("仿真系统集成测试")
    print("=" * 60)

    # 1. 导入必要模块
    print("\n[步骤1] 导入模块")
    from core.base_simulator import BaseSimulator
    from scenarios.straight_scenario import StraightScenario
    from utils.observation_builder import ObservationBuilder

    print("  [OK] 所有模块导入成功")

    # 2. 创建场景
    print("\n[步骤2] 创建测试场景")
    scenario = StraightScenario(
        start_x=0.0,
        start_y=0.0,
        length=100.0,
        heading=0.0,
        reference_speed=10.0,
        sampling_distance=1.0,
        name="集成测试场景"
    )
    print(f"  [OK] {scenario}")

    # 3. 创建控制器
    print("\n[步骤3] 创建Pure Pursuit控制器")
    controller = SimplePurePursuitController(
        lookahead_distance=8.0,
        kp_speed=0.8
    )
    print(f"  [OK] 控制器创建成功")

    # 4. 创建观测构建器
    print("\n[步骤4] 创建观测构建器")
    obs_builder = ObservationBuilder(dt=0.05)
    print(f"  [OK] 观测构建器创建成功")

    # 5. 创建仿真器
    print("\n[步骤5] 创建仿真器")
    simulator = BaseSimulator(dt=0.05, max_steps=3000)
    print(f"  [OK] 仿真器创建成功")

    # 6. 重置仿真器并设置场景
    print("\n[步骤6] 初始化仿真")
    simulator.reset(scenario, controller, obs_builder)
    print(f"  [OK] 仿真器已重置")

    # 7. 运行仿真
    print("\n[步骤7] 运行仿真")
    result = simulator.run(verbose=True)

    # 8. 输出结果
    print("\n" + "=" * 60)
    print("仿真结果统计")
    print("=" * 60)
    print(f"成功: {result['success']}")
    print(f"终止原因: {result['end_reason']}")
    print(f"总步数: {result['performance']['steps']}")
    print(f"仿真时间: {result['total_time']:.2f}s")
    print(f"实际耗时: {result['real_time']:.3f}s")
    print(f"实时率: {result['performance']['realtime_factor']:.1f}x")

    # 9. 分析误差
    history = result['history']
    data = history.to_numpy()

    print("\n误差统计:")
    print(f"  横向误差: 最大={np.max(np.abs(data['lateral_error'])):.3f}m, "
          f"均值={np.mean(np.abs(data['lateral_error'])):.3f}m, "
          f"RMS={np.sqrt(np.mean(data['lateral_error']**2)):.3f}m")
    print(f"  航向误差: 最大={np.degrees(np.max(np.abs(data['heading_error']))):.2f}°, "
          f"均值={np.degrees(np.mean(np.abs(data['heading_error']))):.2f}°")
    print(f"  速度误差: 最大={np.max(np.abs(data['velocity_error'])):.2f}m/s, "
          f"均值={np.mean(np.abs(data['velocity_error'])):.2f}m/s")

    print("\n最终状态:")
    print(f"  位置: ({data['x'][-1]:.2f}, {data['y'][-1]:.2f})")
    print(f"  速度: {data['v'][-1]:.2f} m/s")
    print(f"  距离目标: {np.sqrt((data['x'][-1] - scenario.reference_trajectory[-1,0])**2 + (data['y'][-1] - scenario.reference_trajectory[-1,1])**2):.2f}m")

    # 10. 计算性能指标
    print("\n[步骤8] 计算性能指标")
    try:
        from utils.metrics_calculator import MetricsCalculator

        calculator = MetricsCalculator()
        metrics = calculator.calculate_all(data, scenario)
        calculator.print_metrics_report(metrics)

    except ImportError:
        print("  [WARN] 指标计算模块未安装，跳过指标计算")
    except Exception as e:
        print(f"  [ERROR] 指标计算错误: {e}")

    # 11. 可视化结果（使用Visualizer）
    print("\n[步骤9] 生成可视化图表")
    try:
        from utils.visualizer import Visualizer
        import os

        visualizer = Visualizer(figsize=(18, 10), dpi=150)

        # 生成完整结果图表
        output_path = os.path.join(os.path.dirname(__file__), '..', 'test_simulator_result.png')
        visualizer.plot_full_results(data, scenario, save_path=output_path, show=False)

        # 生成轨迹大图
        trajectory_path = os.path.join(os.path.dirname(__file__), '..', 'test_simulator_trajectory.png')
        visualizer.plot_trajectory_only(data, scenario, save_path=trajectory_path, show=False)

    except ImportError:
        print("  [WARN] 可视化模块未安装，跳过可视化")
    except Exception as e:
        print(f"  [ERROR] 可视化错误: {e}")

    print("\n" + "=" * 60)
    print("集成测试完成！")
    print("=" * 60)

    return result


if __name__ == '__main__':
    result = test_simulation()
