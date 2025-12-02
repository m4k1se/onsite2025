#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
观测数据构建器

为规划控制算法构建标准化的观测数据结构。
简化版本，适用于单车直道跟踪场景。
"""

import math
from typing import Dict, Union


class ObjectStatus:
    """
    物体状态类

    通用状态信息，适用于自车和其他障碍物。
    """

    def __init__(self, **kwargs):
        """
        初始化物体状态

        参数:
            **kwargs: 状态变量键值对
                - x (float): X坐标 (m)
                - y (float): Y坐标 (m)
                - v (float): 速度 (m/s)
                - a (float): 加速度 (m/s²)
                - yaw (float): 航向角 (rad)
                - width (float): 宽度 (m)
                - length (float): 长度 (m)
                - time (float): 时间戳 (s)
        """
        self.x = 0.0
        self.y = 0.0
        self.v = 0.0
        self.a = 0.0
        self.yaw = 0.0
        self.width = 0.0
        self.length = 0.0
        self.time = 0.0
        self.update(**kwargs)

    def __str__(self):
        """字符串表示"""
        return str(vars(self))

    def update(self, **kwargs):
        """
        更新状态变量

        参数:
            **kwargs: 要更新的状态变量键值对
        """
        for key, value in kwargs.items():
            if hasattr(self, key):
                # 归一化航向角到 [0, 2π)
                if key == 'yaw':
                    value = value % (2 * math.pi)
                setattr(self, key, round(value, 3))


class EgoStatus(ObjectStatus):
    """
    自车状态类

    继承自ObjectStatus，增加方向盘转角信息。
    """

    def __init__(self, **kwargs):
        """
        初始化自车状态

        参数:
            **kwargs: 状态变量键值对（包含ObjectStatus的所有参数）
                - rot (float): 方向盘转角 (rad)，额外参数
        """
        self.rot = 0.0  # 方向盘转角
        super().__init__(**kwargs)


class Observation:
    """
    观测数据类

    封装自车状态、周围物体、交通灯和测试信息。
    简化版本仅包含自车状态和时间信息。
    """

    def __init__(self):
        """初始化观测数据"""
        # 自车状态
        self.ego_info = EgoStatus()

        # 周围物体（预留接口，当前为空）
        self.object_info: Dict[str, Dict[str, ObjectStatus]] = {
            'vehicle': {},      # 其他车辆
            'pedestrian': {},   # 行人
            'cone': {},         # 锥桶
            'construction': {}, # 施工区域
        }

        # 交通灯信息（预留）
        self.light_info = ""

        # 测试/仿真信息
        self.test_info = {
            "t": 0.0,    # 当前仿真时间 (s)
            "dt": 0.05,  # 时间步长 (s)
            "end": -1,   # 结束标志 (1=完成, 0=失败, -1=运行中)
        }

    def __str__(self):
        """字符串表示"""
        result = ""
        result += f"- ego_info: {str(self.ego_info)}\n"
        result += "- object_info: \n"
        for category, objects in self.object_info.items():
            if objects:
                result += f"  + \"{category}\":\n"
                for obj_name, obj_status in objects.items():
                    result += f"      \"{obj_name}\" - {str(obj_status)}\n"
        result += f"- light_info: {self.light_info}\n"
        result += f"- test_info: {self.test_info}\n"
        return result

    def update_ego_info(self, **kwargs):
        """
        更新自车状态

        参数:
            **kwargs: 自车状态变量键值对
        """
        self.ego_info.update(**kwargs)

    def update_test_info(self, **kwargs):
        """
        更新测试信息

        参数:
            **kwargs: 测试信息键值对 (t, dt, end)
        """
        self.test_info.update(**kwargs)

    def update_object_info(self, category: str, obj_name: str, **kwargs):
        """
        更新或添加物体信息

        参数:
            category (str): 物体类别 ('vehicle', 'pedestrian', 'cone', 'construction')
            obj_name (str): 物体唯一标识符
            **kwargs: 物体状态变量键值对
        """
        if category in self.object_info.keys():
            obj_name = str(obj_name)
            if obj_name not in self.object_info[category].keys():
                self.object_info[category][obj_name] = ObjectStatus()
            self.object_info[category][obj_name].update(**kwargs)

    def erase_object_info(self):
        """清空所有物体信息（保留类别结构）"""
        for category in self.object_info.keys():
            self.object_info[category] = {}


class ObservationBuilder:
    """
    观测数据构建器

    从仿真状态构建标准化的Observation对象，供规划控制算法使用。
    """

    def __init__(self, dt=0.05, ego_width=2.0, ego_length=5.0):
        """
        初始化观测构建器

        参数:
            dt (float): 仿真时间步长 (s)
            ego_width (float): 自车宽度 (m)
            ego_length (float): 自车长度 (m)
        """
        self.dt = dt
        self.ego_width = ego_width
        self.ego_length = ego_length

    def build(self, vehicle_dynamics, current_time, end_flag=-1):
        """
        从车辆动力学状态构建观测对象

        参数:
            vehicle_dynamics: VehicleDynamics对象
            current_time (float): 当前仿真时间 (s)
            end_flag (int): 结束标志 (1=完成, 0=失败, -1=运行中)

        返回:
            Observation: 观测数据对象
        """
        obs = Observation()

        # 更新自车状态
        obs.update_ego_info(
            x=vehicle_dynamics.x,
            y=vehicle_dynamics.y,
            v=vehicle_dynamics.v,
            a=0.0,  # 加速度需要从控制输入获取（这里默认为0）
            yaw=vehicle_dynamics.yaw,
            width=self.ego_width,
            length=self.ego_length,
            time=current_time
        )

        # 更新测试信息
        obs.update_test_info(
            t=current_time,
            dt=self.dt,
            end=end_flag
        )

        return obs

    def build_from_state(self, x, y, yaw, v, a=0.0, rot=0.0,
                        current_time=0.0, end_flag=-1):
        """
        从显式状态变量构建观测对象

        参数:
            x (float): X坐标 (m)
            y (float): Y坐标 (m)
            yaw (float): 航向角 (rad)
            v (float): 速度 (m/s)
            a (float): 加速度 (m/s²)
            rot (float): 方向盘转角 (rad)
            current_time (float): 当前时间 (s)
            end_flag (int): 结束标志

        返回:
            Observation: 观测数据对象
        """
        obs = Observation()

        obs.update_ego_info(
            x=x,
            y=y,
            v=v,
            a=a,
            yaw=yaw,
            rot=rot,
            width=self.ego_width,
            length=self.ego_length,
            time=current_time
        )

        obs.update_test_info(
            t=current_time,
            dt=self.dt,
            end=end_flag
        )

        return obs


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("ObservationBuilder 单元测试")
    print("=" * 60)

    # 测试1：创建观测构建器
    print("\n[测试1] 创建观测构建器")
    builder = ObservationBuilder(dt=0.05, ego_width=2.0, ego_length=5.0)
    print(f"  [OK] 构建器创建成功: dt={builder.dt}s, "
          f"车辆尺寸={builder.ego_length}m×{builder.ego_width}m")

    # 测试2：从显式状态构建观测
    print("\n[测试2] 从显式状态构建观测")
    obs = builder.build_from_state(
        x=100.0, y=50.0, yaw=0.5, v=15.0, a=0.5,
        current_time=1.0, end_flag=-1
    )
    print(f"  [OK] 观测构建成功")
    print(f"  自车位置: ({obs.ego_info.x}, {obs.ego_info.y})")
    print(f"  自车速度: {obs.ego_info.v} m/s")
    print(f"  自车航向角: {obs.ego_info.yaw:.3f} rad = {math.degrees(obs.ego_info.yaw):.1f}°")
    print(f"  仿真时间: {obs.test_info['t']}s")

    # 测试3：从VehicleDynamics对象构建观测
    print("\n[测试3] 从VehicleDynamics对象构建观测")
    try:
        # 需要导入VehicleDynamics
        import sys
        import os
        current_dir = os.path.dirname(os.path.abspath(__file__))
        sys.path.insert(0, os.path.dirname(current_dir))

        from core.vehicle_dynamics import VehicleDynamics

        vehicle = VehicleDynamics(x0=0, y0=0, yaw0=0, v0=10.0)
        obs2 = builder.build(vehicle, current_time=2.5, end_flag=-1)
        print(f"  [OK] 从VehicleDynamics构建成功")
        print(f"  自车位置: ({obs2.ego_info.x}, {obs2.ego_info.y})")
        print(f"  自车速度: {obs2.ego_info.v} m/s")

    except ImportError as e:
        print(f"  [WARN] VehicleDynamics未找到，跳过此测试: {e}")

    # 测试4：完整观测对象字符串表示
    print("\n[测试4] 观测对象完整输出")
    print(obs)

    # 测试5：更新物体信息
    print("\n[测试5] 添加其他物体信息")
    obs.update_object_info('vehicle', 'car_001', x=120.0, y=52.0, v=12.0)
    obs.update_object_info('cone', 'cone_001', x=110.0, y=48.0)
    print(f"  [OK] 添加了 {len(obs.object_info['vehicle'])} 辆车辆")
    print(f"  [OK] 添加了 {len(obs.object_info['cone'])} 个锥桶")
    print(obs)

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
