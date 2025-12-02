#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
场景基类

定义仿真场景的通用接口和数据结构。
"""

import numpy as np
from abc import ABC, abstractmethod


class BaseScenario(ABC):
    """
    场景基类（抽象类）

    所有场景类型必须继承此基类并实现必要的方法。

    场景定义了：
    - 初始状态（位置、速度、航向）
    - 参考轨迹（目标路径）
    - 速度限制
    - 终止条件
    """

    def __init__(self, name="BaseScenario"):
        """
        初始化场景

        参数:
            name (str): 场景名称
        """
        self.name = name

        # 初始状态
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.start_v = 0.0

        # 参考轨迹 (N, 4): [x, y, yaw, v_ref]
        self.reference_trajectory = None

        # 速度限制
        self.max_speed = 20.0  # m/s (约72 km/h)
        self.min_speed = 0.0   # m/s

        # 终止条件
        self.max_time = 100.0    # 最大仿真时间 (s)
        self.goal_tolerance = 2.0  # 到达目标的距离容差 (m)

    @abstractmethod
    def generate_reference_trajectory(self):
        """
        生成参考轨迹（抽象方法，子类必须实现）

        返回:
            numpy.ndarray: 参考轨迹数组 (N, 4)
                每行: [x, y, yaw, v_ref]
        """
        pass

    def get_initial_state(self):
        """
        获取初始状态

        返回:
            dict: 初始状态字典
                - x (float): 初始 x 坐标
                - y (float): 初始 y 坐标
                - yaw (float): 初始航向角 (rad)
                - v (float): 初始速度 (m/s)
        """
        return {
            'x': self.start_x,
            'y': self.start_y,
            'yaw': self.start_yaw,
            'v': self.start_v
        }

    def get_goal_position(self):
        """
        获取目标位置（轨迹终点）

        返回:
            tuple: (goal_x, goal_y)
        """
        if self.reference_trajectory is None:
            return None
        return (self.reference_trajectory[-1, 0],
                self.reference_trajectory[-1, 1])

    def is_goal_reached(self, x, y):
        """
        判断是否到达目标位置

        参数:
            x (float): 当前 x 坐标
            y (float): 当前 y 坐标

        返回:
            bool: 是否到达目标
        """
        goal_pos = self.get_goal_position()
        if goal_pos is None:
            return False

        goal_x, goal_y = goal_pos
        distance = np.sqrt((x - goal_x)**2 + (y - goal_y)**2)
        return distance <= self.goal_tolerance

    def validate(self):
        """
        验证场景配置是否有效

        返回:
            bool: 场景是否有效
            str: 错误信息（如果有）
        """
        if self.reference_trajectory is None:
            return False, "参考轨迹未生成"

        if len(self.reference_trajectory) < 2:
            return False, "参考轨迹点数不足"

        if self.max_speed <= 0:
            return False, "最大速度必须为正数"

        if self.max_time <= 0:
            return False, "最大仿真时间必须为正数"

        return True, ""

    def __repr__(self):
        """字符串表示"""
        return (f"{self.__class__.__name__}(name='{self.name}', "
                f"start=({self.start_x:.1f}, {self.start_y:.1f}), "
                f"traj_points={len(self.reference_trajectory) if self.reference_trajectory is not None else 0})")


if __name__ == '__main__':
    # 基类不能直接实例化（抽象类）
    print("=" * 60)
    print("BaseScenario 基类测试")
    print("=" * 60)

    print("\n[测试] BaseScenario是抽象类，不能直接实例化")
    try:
        scenario = BaseScenario()
        print("  [ERROR] 不应该能实例化抽象类")
    except TypeError as e:
        print(f"  [OK] 正确阻止实例化: {e}")

    print("\n" + "=" * 60)
    print("基类测试完成！")
    print("=" * 60)
