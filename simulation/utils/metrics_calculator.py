#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
仿真指标计算器

计算和评估仿真结果的各项性能指标，包括：
- 轨迹跟踪精度
- 安全性
- 舒适性
- 规划合理性
"""

import numpy as np
from typing import Dict, Any


class MetricsCalculator:
    """
    仿真指标计算器

    从仿真历史数据中提取和计算各种性能指标。
    """

    def __init__(self):
        """初始化指标计算器"""
        pass

    def calculate_all(self, history_data, scenario=None):
        """
        计算所有指标

        参数:
            history_data (dict): 仿真历史数据（numpy格式）
            scenario: 场景对象（可选）

        返回:
            dict: 所有指标的字典
        """
        metrics = {}

        # 1. 轨迹跟踪精度指标
        metrics['tracking'] = self.calculate_tracking_metrics(history_data)

        # 2. 安全性指标
        metrics['safety'] = self.calculate_safety_metrics(history_data, scenario)

        # 3. 舒适性指标
        metrics['comfort'] = self.calculate_comfort_metrics(history_data)

        # 4. 规划合理性指标
        metrics['planning'] = self.calculate_planning_metrics(history_data, scenario)

        # 5. 综合评分
        metrics['overall_score'] = self.calculate_overall_score(metrics)

        return metrics

    def calculate_tracking_metrics(self, data):
        """
        计算轨迹跟踪精度指标

        参数:
            data (dict): 仿真历史数据

        返回:
            dict: 跟踪精度指标
        """
        metrics = {}

        # 横向误差统计
        lateral_error = data['lateral_error']
        metrics['lateral_error_mean'] = float(np.mean(np.abs(lateral_error)))
        metrics['lateral_error_max'] = float(np.max(np.abs(lateral_error)))
        metrics['lateral_error_rms'] = float(np.sqrt(np.mean(lateral_error**2)))
        metrics['lateral_error_std'] = float(np.std(lateral_error))

        # 航向误差统计（转换为度）
        heading_error = data['heading_error']
        metrics['heading_error_mean_deg'] = float(np.degrees(np.mean(np.abs(heading_error))))
        metrics['heading_error_max_deg'] = float(np.degrees(np.max(np.abs(heading_error))))
        metrics['heading_error_rms_deg'] = float(np.degrees(np.sqrt(np.mean(heading_error**2))))
        metrics['heading_error_std_deg'] = float(np.degrees(np.std(heading_error)))

        # 速度误差统计
        velocity_error = data['velocity_error']
        metrics['velocity_error_mean'] = float(np.mean(np.abs(velocity_error)))
        metrics['velocity_error_max'] = float(np.max(np.abs(velocity_error)))
        metrics['velocity_error_rms'] = float(np.sqrt(np.mean(velocity_error**2)))

        # 位置误差（欧几里得距离）
        position_error = np.sqrt(
            (data['x'] - data['ref_x'])**2 +
            (data['y'] - data['ref_y'])**2
        )
        metrics['position_error_mean'] = float(np.mean(position_error))
        metrics['position_error_max'] = float(np.max(position_error))

        return metrics

    def calculate_safety_metrics(self, data, scenario=None):
        """
        计算安全性指标

        参数:
            data (dict): 仿真历史数据
            scenario: 场景对象

        返回:
            dict: 安全性指标
        """
        metrics = {}

        # 最大横向偏离
        max_lateral_deviation = float(np.max(np.abs(data['lateral_error'])))
        metrics['max_lateral_deviation'] = max_lateral_deviation

        # 是否超出安全范围（假设±3米为安全边界）
        safety_boundary = 3.0
        violations = np.abs(data['lateral_error']) > safety_boundary
        metrics['safety_violations'] = int(np.sum(violations))
        metrics['safety_violation_rate'] = float(np.mean(violations))

        # 是否成功完成（到达目标）
        if scenario is not None:
            final_x = data['x'][-1]
            final_y = data['y'][-1]
            goal_reached = scenario.is_goal_reached(final_x, final_y)
            metrics['goal_reached'] = bool(goal_reached)

            # 最终与目标的距离
            goal_pos = scenario.get_goal_position()
            if goal_pos is not None:
                final_distance = np.sqrt(
                    (final_x - goal_pos[0])**2 +
                    (final_y - goal_pos[1])**2
                )
                metrics['final_distance_to_goal'] = float(final_distance)
        else:
            metrics['goal_reached'] = None
            metrics['final_distance_to_goal'] = None

        # 速度安全性（是否超速）
        if scenario is not None:
            overspeeding = data['v'] > scenario.max_speed
            metrics['overspeeding_violations'] = int(np.sum(overspeeding))
            metrics['overspeeding_rate'] = float(np.mean(overspeeding))
        else:
            metrics['overspeeding_violations'] = 0
            metrics['overspeeding_rate'] = 0.0

        return metrics

    def calculate_comfort_metrics(self, data):
        """
        计算舒适性指标

        参数:
            data (dict): 仿真历史数据

        返回:
            dict: 舒适性指标
        """
        metrics = {}

        # 纵向加速度统计
        acceleration = data['a']
        metrics['acc_mean'] = float(np.mean(np.abs(acceleration)))
        metrics['acc_max'] = float(np.max(acceleration))
        metrics['acc_min'] = float(np.min(acceleration))
        metrics['acc_rms'] = float(np.sqrt(np.mean(acceleration**2)))

        # 舒适性阈值违反（±2 m/s² 为舒适阈值）
        comfort_threshold = 2.0
        acc_violations = np.abs(acceleration) > comfort_threshold
        metrics['acc_comfort_violations'] = int(np.sum(acc_violations))
        metrics['acc_comfort_violation_rate'] = float(np.mean(acc_violations))

        # 急动度（Jerk）：加速度变化率
        if len(acceleration) > 1:
            dt = data['time'][1] - data['time'][0]
            jerk = np.diff(acceleration) / dt
            metrics['jerk_mean'] = float(np.mean(np.abs(jerk)))
            metrics['jerk_max'] = float(np.max(np.abs(jerk)))
            metrics['jerk_rms'] = float(np.sqrt(np.mean(jerk**2)))
        else:
            metrics['jerk_mean'] = 0.0
            metrics['jerk_max'] = 0.0
            metrics['jerk_rms'] = 0.0

        # 横向加速度（通过速度和转角计算）
        # a_lat = v^2 * tan(delta) / L
        L = 3.0  # 轴距
        lateral_acc = (data['v']**2 * np.tan(data['delta'])) / L
        metrics['lateral_acc_mean'] = float(np.mean(np.abs(lateral_acc)))
        metrics['lateral_acc_max'] = float(np.max(np.abs(lateral_acc)))
        metrics['lateral_acc_rms'] = float(np.sqrt(np.mean(lateral_acc**2)))

        # 横向加速度舒适性阈值（±1.5 m/s²）
        lateral_comfort_threshold = 1.5
        lat_acc_violations = np.abs(lateral_acc) > lateral_comfort_threshold
        metrics['lateral_acc_comfort_violations'] = int(np.sum(lat_acc_violations))

        # 转角统计
        steering = data['delta']
        metrics['steering_mean_deg'] = float(np.degrees(np.mean(np.abs(steering))))
        metrics['steering_max_deg'] = float(np.degrees(np.max(np.abs(steering))))

        # 转角变化率（平滑度）
        if len(steering) > 1:
            dt = data['time'][1] - data['time'][0]
            steering_rate = np.diff(steering) / dt
            metrics['steering_rate_mean'] = float(np.degrees(np.mean(np.abs(steering_rate))))
            metrics['steering_rate_max'] = float(np.degrees(np.max(np.abs(steering_rate))))
        else:
            metrics['steering_rate_mean'] = 0.0
            metrics['steering_rate_max'] = 0.0

        return metrics

    def calculate_planning_metrics(self, data, scenario=None):
        """
        计算规划合理性指标

        参数:
            data (dict): 仿真历史数据
            scenario: 场景对象

        返回:
            dict: 规划合理性指标
        """
        metrics = {}

        # 实际行驶路径长度
        if len(data['x']) > 1:
            dx = np.diff(data['x'])
            dy = np.diff(data['y'])
            path_length = float(np.sum(np.sqrt(dx**2 + dy**2)))
            metrics['actual_path_length'] = path_length
        else:
            metrics['actual_path_length'] = 0.0

        # 参考路径长度
        if scenario is not None and hasattr(scenario, 'reference_trajectory'):
            ref_traj = scenario.reference_trajectory
            if len(ref_traj) > 1:
                dx_ref = np.diff(ref_traj[:, 0])
                dy_ref = np.diff(ref_traj[:, 1])
                ref_length = float(np.sum(np.sqrt(dx_ref**2 + dy_ref**2)))
                metrics['reference_path_length'] = ref_length

                # 路径效率（实际/参考）
                if ref_length > 0:
                    metrics['path_efficiency'] = metrics['actual_path_length'] / ref_length
                else:
                    metrics['path_efficiency'] = 1.0
            else:
                metrics['reference_path_length'] = 0.0
                metrics['path_efficiency'] = 1.0
        else:
            metrics['reference_path_length'] = None
            metrics['path_efficiency'] = None

        # 时间统计
        total_time = data['time'][-1] - data['time'][0]
        metrics['total_time'] = float(total_time)

        # 平均速度
        if total_time > 0:
            metrics['average_speed'] = metrics['actual_path_length'] / total_time
        else:
            metrics['average_speed'] = 0.0

        # 与参考速度的偏差
        metrics['avg_velocity_deviation'] = float(np.mean(np.abs(data['velocity_error'])))

        # 停止次数（速度降到0.1 m/s以下）
        stopped = data['v'] < 0.1
        if len(stopped) > 1:
            # 检测从运动到停止的转换
            stop_transitions = np.diff(stopped.astype(int)) > 0
            metrics['stop_count'] = int(np.sum(stop_transitions))
        else:
            metrics['stop_count'] = 0

        # 控制平滑度得分（基于转角变化率的标准差）
        if 'steering_rate_mean' in self.calculate_comfort_metrics(data):
            comfort = self.calculate_comfort_metrics(data)
            # 转角变化率越小，平滑度越高（满分100）
            steering_smoothness = max(0, 100 - comfort['steering_rate_mean'] * 2)
            metrics['control_smoothness_score'] = float(steering_smoothness)
        else:
            metrics['control_smoothness_score'] = 100.0

        return metrics

    def calculate_overall_score(self, metrics):
        """
        计算综合评分（0-100分）

        参数:
            metrics (dict): 各项指标

        返回:
            dict: 综合评分
        """
        scores = {}

        # 1. 跟踪精度得分（40分）
        tracking = metrics['tracking']
        # 横向误差RMS < 0.1m: 满分，> 1m: 0分
        lateral_score = max(0, min(20, 20 * (1 - tracking['lateral_error_rms'])))
        # 航向误差RMS < 2°: 满分，> 10°: 0分
        heading_score = max(0, min(10, 10 * (1 - tracking['heading_error_rms_deg'] / 10)))
        # 速度误差RMS < 1m/s: 满分，> 5m/s: 0分
        velocity_score = max(0, min(10, 10 * (1 - tracking['velocity_error_rms'] / 5)))

        tracking_score = lateral_score + heading_score + velocity_score
        scores['tracking_score'] = float(tracking_score)

        # 2. 安全性得分（30分）
        safety = metrics['safety']
        # 无安全违规：满分
        safety_score = 30.0
        if safety['safety_violations'] > 0:
            safety_score -= safety['safety_violations'] * 2  # 每次违规扣2分
        if safety['overspeeding_violations'] > 0:
            safety_score -= safety['overspeeding_violations'] * 1  # 超速扣1分
        if safety['goal_reached'] is False:
            safety_score -= 10  # 未到达目标扣10分

        safety_score = max(0, safety_score)
        scores['safety_score'] = float(safety_score)

        # 3. 舒适性得分（20分）
        comfort = metrics['comfort']
        # 加速度舒适性
        acc_score = 10.0
        if comfort['acc_comfort_violations'] > 0:
            acc_score -= comfort['acc_comfort_violations'] * 0.5
        acc_score = max(0, acc_score)

        # 急动度（Jerk < 3: 满分，> 10: 0分）
        jerk_score = max(0, min(10, 10 * (1 - comfort['jerk_rms'] / 10)))

        comfort_score = acc_score + jerk_score
        scores['comfort_score'] = float(comfort_score)

        # 4. 规划合理性得分（10分）
        planning = metrics['planning']
        # 路径效率（1.0最优，>1.2: 0分）
        if planning['path_efficiency'] is not None:
            efficiency_score = max(0, min(10, 10 * (1.2 - planning['path_efficiency']) / 0.2))
        else:
            efficiency_score = 5.0  # 默认中等分数

        planning_score = efficiency_score
        scores['planning_score'] = float(planning_score)

        # 总分
        total_score = (tracking_score + safety_score + comfort_score + planning_score)
        scores['total_score'] = float(total_score)

        # 等级评定
        if total_score >= 90:
            scores['grade'] = 'A'
        elif total_score >= 80:
            scores['grade'] = 'B'
        elif total_score >= 70:
            scores['grade'] = 'C'
        elif total_score >= 60:
            scores['grade'] = 'D'
        else:
            scores['grade'] = 'F'

        return scores

    def print_metrics_report(self, metrics):
        """
        打印格式化的指标报告

        参数:
            metrics (dict): 计算得到的所有指标
        """
        print("\n" + "=" * 70)
        print("仿真性能指标报告")
        print("=" * 70)

        # 1. 跟踪精度
        print("\n[1] 轨迹跟踪精度")
        print("-" * 70)
        tracking = metrics['tracking']
        print(f"  横向误差:")
        print(f"    - RMS: {tracking['lateral_error_rms']:.4f} m")
        print(f"    - 最大值: {tracking['lateral_error_max']:.4f} m")
        print(f"    - 平均值: {tracking['lateral_error_mean']:.4f} m")
        print(f"  航向误差:")
        print(f"    - RMS: {tracking['heading_error_rms_deg']:.3f} °")
        print(f"    - 最大值: {tracking['heading_error_max_deg']:.3f} °")
        print(f"    - 平均值: {tracking['heading_error_mean_deg']:.3f} °")
        print(f"  速度误差:")
        print(f"    - RMS: {tracking['velocity_error_rms']:.3f} m/s")
        print(f"    - 最大值: {tracking['velocity_error_max']:.3f} m/s")

        # 2. 安全性
        print("\n[2] 安全性")
        print("-" * 70)
        safety = metrics['safety']
        print(f"  最大横向偏离: {safety['max_lateral_deviation']:.3f} m")
        print(f"  安全违规次数: {safety['safety_violations']}")
        print(f"  超速违规次数: {safety['overspeeding_violations']}")
        if safety['goal_reached'] is not None:
            print(f"  到达目标: {'是' if safety['goal_reached'] else '否'}")
            if safety['final_distance_to_goal'] is not None:
                print(f"  最终距离目标: {safety['final_distance_to_goal']:.3f} m")

        # 3. 舒适性
        print("\n[3] 舒适性")
        print("-" * 70)
        comfort = metrics['comfort']
        print(f"  纵向加速度:")
        print(f"    - RMS: {comfort['acc_rms']:.3f} m/s^2")
        print(f"    - 最大值: {comfort['acc_max']:.3f} m/s^2")
        print(f"    - 最小值: {comfort['acc_min']:.3f} m/s^2")
        print(f"    - 舒适性违规: {comfort['acc_comfort_violations']} 次")
        print(f"  急动度 (Jerk):")
        print(f"    - RMS: {comfort['jerk_rms']:.3f} m/s^3")
        print(f"    - 最大值: {comfort['jerk_max']:.3f} m/s^3")
        print(f"  横向加速度:")
        print(f"    - RMS: {comfort['lateral_acc_rms']:.3f} m/s^2")
        print(f"    - 最大值: {comfort['lateral_acc_max']:.3f} m/s^2")

        # 4. 规划合理性
        print("\n[4] 规划合理性")
        print("-" * 70)
        planning = metrics['planning']
        print(f"  实际路径长度: {planning['actual_path_length']:.2f} m")
        if planning['reference_path_length'] is not None:
            print(f"  参考路径长度: {planning['reference_path_length']:.2f} m")
            print(f"  路径效率: {planning['path_efficiency']:.4f}")
        print(f"  总时间: {planning['total_time']:.2f} s")
        print(f"  平均速度: {planning['average_speed']:.2f} m/s")
        print(f"  停止次数: {planning['stop_count']}")
        print(f"  控制平滑度得分: {planning['control_smoothness_score']:.1f}/100")

        # 5. 综合评分
        print("\n[5] 综合评分")
        print("-" * 70)
        overall = metrics['overall_score']
        print(f"  跟踪精度得分: {overall['tracking_score']:.1f}/40")
        print(f"  安全性得分: {overall['safety_score']:.1f}/30")
        print(f"  舒适性得分: {overall['comfort_score']:.1f}/20")
        print(f"  规划合理性得分: {overall['planning_score']:.1f}/10")
        print(f"\n  总分: {overall['total_score']:.1f}/100")
        print(f"  等级: {overall['grade']}")

        print("\n" + "=" * 70)


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("MetricsCalculator 单元测试")
    print("=" * 60)

    # 生成测试数据
    print("\n[测试1] 生成测试数据")
    t = np.linspace(0, 10, 200)
    test_data = {
        'time': t,
        'x': 10 * t,
        'y': 0.5 * np.sin(0.5 * t),
        'yaw': 0.1 * np.sin(0.5 * t),
        'v': 10 + 0.5 * np.sin(t),
        'a': 0.3 * np.cos(t),
        'delta': 0.05 * np.sin(t),
        'ref_x': 10 * t,
        'ref_y': np.zeros_like(t),
        'ref_yaw': np.zeros_like(t),
        'ref_v': 10 * np.ones_like(t),
        'lateral_error': 0.5 * np.sin(0.5 * t),
        'heading_error': 0.1 * np.sin(0.5 * t),
        'velocity_error': 0.5 * np.sin(t),
    }
    print("  [OK] 测试数据生成成功")

    # 测试2: 创建计算器
    print("\n[测试2] 创建指标计算器")
    calculator = MetricsCalculator()
    print("  [OK] 指标计算器创建成功")

    # 测试3: 计算所有指标
    print("\n[测试3] 计算所有指标")
    metrics = calculator.calculate_all(test_data)
    print("  [OK] 指标计算完成")
    print(f"  跟踪指标数: {len(metrics['tracking'])}")
    print(f"  安全指标数: {len(metrics['safety'])}")
    print(f"  舒适指标数: {len(metrics['comfort'])}")
    print(f"  规划指标数: {len(metrics['planning'])}")
    print(f"  综合得分: {metrics['overall_score']['total_score']:.1f}/100 ({metrics['overall_score']['grade']})")

    # 测试4: 打印报告
    print("\n[测试4] 打印指标报告")
    calculator.print_metrics_report(metrics)

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
