#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
仿真器基类

管理仿真循环、状态更新和数据记录。
"""

import numpy as np
from typing import Dict, List, Optional
import time

# 处理相对导入
try:
    from .vehicle_dynamics import VehicleDynamics
except ImportError:
    from vehicle_dynamics import VehicleDynamics


class SimulationHistory:
    """
    仿真历史数据记录

    记录仿真过程中的所有状态和控制量。
    """

    def __init__(self):
        """初始化历史记录"""
        self.time = []          # 时间序列 (s)
        self.x = []             # X坐标 (m)
        self.y = []             # Y坐标 (m)
        self.yaw = []           # 航向角 (rad)
        self.v = []             # 速度 (m/s)
        self.a = []             # 加速度 (m/s²)
        self.delta = []         # 前轮转角 (rad)

        # 参考轨迹（最近点）
        self.ref_x = []         # 参考X坐标
        self.ref_y = []         # 参考Y坐标
        self.ref_yaw = []       # 参考航向角
        self.ref_v = []         # 参考速度

        # 误差
        self.lateral_error = []     # 横向误差 (m)
        self.heading_error = []     # 航向误差 (rad)
        self.velocity_error = []    # 速度误差 (m/s)

    def append(self, t, vehicle, control, reference, errors):
        """
        添加一帧数据

        参数:
            t (float): 当前时间
            vehicle (VehicleDynamics): 车辆状态
            control (dict): 控制量 {'a': float, 'delta': float}
            reference (dict): 参考值 {'x', 'y', 'yaw', 'v'}
            errors (dict): 误差 {'lateral', 'heading', 'velocity'}
        """
        self.time.append(t)
        self.x.append(vehicle.x)
        self.y.append(vehicle.y)
        self.yaw.append(vehicle.yaw)
        self.v.append(vehicle.v)
        self.a.append(control['a'])
        self.delta.append(control['delta'])

        self.ref_x.append(reference['x'])
        self.ref_y.append(reference['y'])
        self.ref_yaw.append(reference['yaw'])
        self.ref_v.append(reference['v'])

        self.lateral_error.append(errors['lateral'])
        self.heading_error.append(errors['heading'])
        self.velocity_error.append(errors['velocity'])

    def to_numpy(self):
        """
        转换为numpy数组格式

        返回:
            dict: 所有数据的numpy数组形式
        """
        return {
            'time': np.array(self.time),
            'x': np.array(self.x),
            'y': np.array(self.y),
            'yaw': np.array(self.yaw),
            'v': np.array(self.v),
            'a': np.array(self.a),
            'delta': np.array(self.delta),
            'ref_x': np.array(self.ref_x),
            'ref_y': np.array(self.ref_y),
            'ref_yaw': np.array(self.ref_yaw),
            'ref_v': np.array(self.ref_v),
            'lateral_error': np.array(self.lateral_error),
            'heading_error': np.array(self.heading_error),
            'velocity_error': np.array(self.velocity_error),
        }

    def __len__(self):
        """返回记录的帧数"""
        return len(self.time)


class BaseSimulator:
    """
    基础仿真器

    管理仿真循环，集成车辆动力学、场景、观测构建器和规划控制算法。

    仿真流程：
    1. 初始化场景和车辆状态
    2. 循环：
       a. 构建观测数据
       b. 调用规划器获取控制量
       c. 更新车辆状态
       d. 记录数据
       e. 检查终止条件
    3. 返回仿真历史
    """

    def __init__(self, dt=0.05, max_steps=10000):
        """
        初始化仿真器

        参数:
            dt (float): 仿真时间步长 (s)
            max_steps (int): 最大仿真步数
        """
        self.dt = dt
        self.max_steps = max_steps

        # 核心组件（由外部设置）
        self.vehicle = None          # VehicleDynamics
        self.scenario = None         # BaseScenario
        self.observation_builder = None  # ObservationBuilder
        self.planner = None          # 规划控制器

        # 仿真状态
        self.current_time = 0.0
        self.step_count = 0
        self.history = SimulationHistory()
        self.is_running = False

        # 性能统计
        self.planner_time_total = 0.0
        self.dynamics_time_total = 0.0

    def reset(self, scenario, planner, observation_builder):
        """
        重置仿真器并设置新场景

        参数:
            scenario: 场景对象
            planner: 规划控制器对象
            observation_builder: 观测构建器
        """
        # 保存组件引用
        self.scenario = scenario
        self.planner = planner
        self.observation_builder = observation_builder

        # 初始化车辆状态
        init_state = scenario.get_initial_state()
        self.vehicle = VehicleDynamics(
            x0=init_state['x'],
            y0=init_state['y'],
            yaw0=init_state['yaw'],
            v0=init_state['v']
        )

        # 重置仿真状态
        self.current_time = 0.0
        self.step_count = 0
        self.history = SimulationHistory()
        self.is_running = False

        # 重置性能统计
        self.planner_time_total = 0.0
        self.dynamics_time_total = 0.0

        # 初始化规划器（传入场景信息）
        # 注意：这里简化处理，实际IDM需要waypoints
        scenario_info = self._build_scenario_info()
        if hasattr(self.planner, 'init'):
            self.planner.init(scenario_info)

    def _build_scenario_info(self):
        """
        构建场景信息字典（供规划器初始化使用）

        返回:
            dict: 场景信息
        """
        # 简化版：仅包含参考轨迹waypoints
        # 格式：[[lon, lat, angle, speed_limit, site_type], ...]
        # 这里使用UTM坐标，实际应该是经纬度，但为了简化直接用XY
        traj = self.scenario.reference_trajectory

        waypoints = []
        for i in range(len(traj)):
            waypoints.append([
                traj[i, 0],  # x (这里简化，实际应该是lon)
                traj[i, 1],  # y (这里简化，实际应该是lat)
                traj[i, 2],  # yaw/angle
                traj[i, 3],  # v_ref/speed_limit
                0            # site_type (0=普通点)
            ])

        return waypoints

    def _find_nearest_reference(self):
        """
        查找当前位置最近的参考轨迹点

        返回:
            dict: 参考点信息 {'x', 'y', 'yaw', 'v', 'idx'}
        """
        traj = self.scenario.reference_trajectory
        current_pos = np.array([self.vehicle.x, self.vehicle.y])

        # 计算到所有轨迹点的距离
        distances = np.sqrt(
            (traj[:, 0] - current_pos[0])**2 +
            (traj[:, 1] - current_pos[1])**2
        )

        # 找到最近点
        nearest_idx = np.argmin(distances)

        return {
            'x': traj[nearest_idx, 0],
            'y': traj[nearest_idx, 1],
            'yaw': traj[nearest_idx, 2],
            'v': traj[nearest_idx, 3],
            'idx': nearest_idx
        }

    def _calculate_errors(self, reference):
        """
        计算跟踪误差

        参数:
            reference (dict): 参考点信息

        返回:
            dict: 误差 {'lateral', 'heading', 'velocity'}
        """
        # 横向误差（垂直于参考轨迹方向的距离）
        dx = self.vehicle.x - reference['x']
        dy = self.vehicle.y - reference['y']
        ref_yaw = reference['yaw']

        # 旋转到车道坐标系
        lateral_error = -dx * np.sin(ref_yaw) + dy * np.cos(ref_yaw)

        # 航向误差
        heading_error = self.vehicle.yaw - ref_yaw
        # 归一化到[-pi, pi]
        heading_error = np.arctan2(np.sin(heading_error), np.cos(heading_error))

        # 速度误差
        velocity_error = self.vehicle.v - reference['v']

        return {
            'lateral': lateral_error,
            'heading': heading_error,
            'velocity': velocity_error
        }

    def _check_termination(self):
        """
        检查仿真终止条件

        返回:
            bool: 是否终止
            int: 终止原因代码 (1=成功, 0=失败, -1=运行中)
            str: 终止原因描述
        """
        # 1. 超过最大步数
        if self.step_count >= self.max_steps:
            return True, 0, f"超过最大步数 ({self.max_steps})"

        # 2. 超过最大时间
        if self.current_time >= self.scenario.max_time:
            return True, 0, f"超过最大时间 ({self.scenario.max_time:.1f}s)"

        # 3. 到达目标
        if self.scenario.is_goal_reached(self.vehicle.x, self.vehicle.y):
            return True, 1, "成功到达目标"

        # 4. 横向偏离过大（偏离5米视为失败）
        if len(self.history.lateral_error) > 0:
            if abs(self.history.lateral_error[-1]) > 5.0:
                return True, 0, f"横向偏离过大 ({self.history.lateral_error[-1]:.2f}m)"

        # 5. 速度超限
        if self.vehicle.v > self.scenario.max_speed * 1.5:
            return True, 0, f"速度超限 ({self.vehicle.v:.1f} m/s)"

        return False, -1, "运行中"

    def step(self):
        """
        执行一步仿真

        返回:
            bool: 是否继续仿真
        """
        # 1. 查找最近参考点
        reference = self._find_nearest_reference()

        # 2. 计算误差
        errors = self._calculate_errors(reference)

        # 3. 构建观测
        observation = self.observation_builder.build(
            self.vehicle,
            self.current_time,
            end_flag=-1
        )

        # 4. 调用规划器（计时）
        planner_start = time.time()
        control_output = self.planner.act(observation)
        planner_end = time.time()
        self.planner_time_total += (planner_end - planner_start)

        # 解析控制输出 [acc, rotate]
        a = control_output[0]      # 加速度
        delta = control_output[1]  # 前轮转角

        # 限制控制量
        a = np.clip(a, -5.0, 3.0)         # 加速度限制
        delta = np.clip(delta, -0.6, 0.6)  # 转角限制 (~±34度)

        # 5. 更新车辆状态（计时）
        dynamics_start = time.time()
        self.vehicle.update(a, delta, self.dt)
        dynamics_end = time.time()
        self.dynamics_time_total += (dynamics_end - dynamics_start)

        # 6. 记录数据
        control = {'a': a, 'delta': delta}
        self.history.append(
            self.current_time,
            self.vehicle,
            control,
            reference,
            errors
        )

        # 7. 更新时间和步数
        self.current_time += self.dt
        self.step_count += 1

        # 8. 检查终止条件
        is_terminated, end_flag, reason = self._check_termination()

        return not is_terminated

    def run(self, verbose=True):
        """
        运行完整仿真

        参数:
            verbose (bool): 是否打印进度信息

        返回:
            dict: 仿真结果
                - history (SimulationHistory): 仿真历史
                - success (bool): 是否成功
                - end_reason (str): 终止原因
                - total_time (float): 总仿真时间 (s)
                - real_time (float): 实际运行时间 (s)
                - performance (dict): 性能统计
        """
        if self.scenario is None or self.planner is None:
            raise RuntimeError("必须先调用reset()设置场景和规划器")

        self.is_running = True
        real_start_time = time.time()

        if verbose:
            print(f"\n{'='*60}")
            print(f"开始仿真: {self.scenario.name}")
            print(f"{'='*60}")
            print(f"时间步长: {self.dt}s")
            print(f"最大步数: {self.max_steps}")
            print(f"初始状态: x={self.vehicle.x:.2f}, y={self.vehicle.y:.2f}, "
                  f"yaw={np.degrees(self.vehicle.yaw):.1f}°, v={self.vehicle.v:.2f}m/s")

        # 仿真主循环
        while self.is_running:
            should_continue = self.step()

            # 定期打印进度
            if verbose and self.step_count % 100 == 0:
                print(f"  步数: {self.step_count}, 时间: {self.current_time:.2f}s, "
                      f"位置: ({self.vehicle.x:.1f}, {self.vehicle.y:.1f}), "
                      f"速度: {self.vehicle.v:.2f}m/s")

            if not should_continue:
                break

        real_end_time = time.time()
        real_time = real_end_time - real_start_time

        # 获取终止信息
        _, end_flag, end_reason = self._check_termination()
        success = (end_flag == 1)

        if verbose:
            print(f"\n{'='*60}")
            print(f"仿真结束: {end_reason}")
            print(f"{'='*60}")
            print(f"总步数: {self.step_count}")
            print(f"仿真时间: {self.current_time:.2f}s")
            print(f"实际耗时: {real_time:.3f}s")
            print(f"实时率: {self.current_time/real_time:.1f}x")
            print(f"规划器平均耗时: {self.planner_time_total/self.step_count*1000:.2f}ms")
            print(f"动力学平均耗时: {self.dynamics_time_total/self.step_count*1000:.2f}ms")

        # 构建结果
        result = {
            'history': self.history,
            'success': success,
            'end_reason': end_reason,
            'total_time': self.current_time,
            'real_time': real_time,
            'performance': {
                'steps': self.step_count,
                'realtime_factor': self.current_time / real_time if real_time > 0 else 0,
                'planner_avg_ms': self.planner_time_total / self.step_count * 1000 if self.step_count > 0 else 0,
                'dynamics_avg_ms': self.dynamics_time_total / self.step_count * 1000 if self.step_count > 0 else 0,
            }
        }

        self.is_running = False
        return result


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("BaseSimulator 单元测试")
    print("=" * 60)

    # 测试需要完整的组件，这里只做基础测试
    print("\n[测试1] 创建仿真器")
    simulator = BaseSimulator(dt=0.05, max_steps=1000)
    print(f"  [OK] 仿真器创建成功: dt={simulator.dt}s, max_steps={simulator.max_steps}")

    print("\n[测试2] SimulationHistory测试")
    history = SimulationHistory()
    print(f"  初始长度: {len(history)}")

    # 模拟添加数据
    from vehicle_dynamics import VehicleDynamics
    vehicle = VehicleDynamics(x0=0, y0=0, yaw0=0, v0=10.0)
    control = {'a': 0.5, 'delta': 0.1}
    reference = {'x': 0, 'y': 0, 'yaw': 0, 'v': 10}
    errors = {'lateral': 0.1, 'heading': 0.01, 'velocity': 0.0}

    history.append(0.0, vehicle, control, reference, errors)
    print(f"  添加1帧后长度: {len(history)}")

    # 转换为numpy
    data = history.to_numpy()
    print(f"  转numpy成功，time数组形状: {data['time'].shape}")

    print("\n" + "=" * 60)
    print("基础测试完成！完整测试需要场景和规划器。")
    print("=" * 60)
