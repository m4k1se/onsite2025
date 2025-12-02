#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
车辆动力学模型 - 单轨模型（Bicycle Model）

实现基于单轨运动学模型的车辆动力学仿真，用于模拟车辆在给定控制指令下的运动状态更新。
"""

import math
import numpy as np


class VehicleDynamics:
    """
    车辆单轨运动学模型

    状态变量：
        - x: 后轴中心 x 坐标 (UTM, m)
        - y: 后轴中心 y 坐标 (UTM, m)
        - yaw: 车辆航向角 (弧度, 范围 [-π, π])
        - v: 车辆速度 (m/s, 非负)

    运动学方程：
        x_{k+1} = x_k + v_k * cos(yaw_k) * dt
        y_{k+1} = y_k + v_k * sin(yaw_k) * dt
        yaw_{k+1} = yaw_k + v_k * tan(delta_k) / L * dt
        v_{k+1} = v_k + a_k * dt

    参数：
        - L: 轴距 (m)，默认 3.0m
        - dt: 时间步长 (s)，默认 0.05s (20Hz)
    """

    def __init__(self, x0=0.0, y0=0.0, yaw0=0.0, v0=0.0, L=3.0):
        """
        初始化车辆动力学模型

        参数:
            x0 (float): 初始 x 坐标 (m)
            y0 (float): 初始 y 坐标 (m)
            yaw0 (float): 初始航向角 (弧度)
            v0 (float): 初始速度 (m/s)
            L (float): 轴距 (m)
        """
        self.x = x0
        self.y = y0
        self.yaw = self._normalize_angle(yaw0)  # 归一化到 [-π, π]
        self.v = max(0.0, v0)  # 速度不能为负

        self.L = L  # 轴距

    def update(self, a, delta, dt=0.05):
        """
        根据控制指令更新车辆状态

        参数:
            a (float): 纵向加速度 (m/s²)
            delta (float): 前轮转角 (度)，负值表示右转，正值表示左转
            dt (float): 时间步长 (s)

        返回:
            tuple: 更新后的状态 (x, y, yaw, v)
        """
        # 转角从度转换为弧度
        delta_rad = math.radians(delta)

        # 状态更新（使用欧拉积分）
        # 位置更新（使用当前速度和航向）
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

        # 航向更新（基于阿克曼转向几何）
        # yaw_dot = v * tan(delta) / L
        if abs(delta_rad) > 1e-6:  # 避免除零
            self.yaw += self.v * math.tan(delta_rad) / self.L * dt
            self.yaw = self._normalize_angle(self.yaw)

        # 速度更新
        self.v += a * dt
        self.v = max(0.0, self.v)  # 速度不能为负

        return self.get_state()

    def get_state(self):
        """
        获取当前车辆状态

        返回:
            tuple: (x, y, yaw, v)
                - x: x 坐标 (m)
                - y: y 坐标 (m)
                - yaw: 航向角 (弧度)
                - v: 速度 (m/s)
        """
        return (self.x, self.y, self.yaw, self.v)

    def get_front_axle_position(self):
        """
        获取前轮中心位置

        返回:
            tuple: (x_f, y_f)
        """
        x_f = self.x + self.L * math.cos(self.yaw)
        y_f = self.y + self.L * math.sin(self.yaw)
        return (x_f, y_f)

    def reset(self, x0=0.0, y0=0.0, yaw0=0.0, v0=0.0):
        """
        重置车辆状态到初始值

        参数:
            x0, y0, yaw0, v0: 同 __init__
        """
        self.x = x0
        self.y = y0
        self.yaw = self._normalize_angle(yaw0)
        self.v = max(0.0, v0)

    def _normalize_angle(self, angle):
        """
        将角度归一化到 [-π, π] 范围

        参数:
            angle (float): 输入角度 (弧度)

        返回:
            float: 归一化后的角度 (弧度)
        """
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def __str__(self):
        """字符串表示，方便调试"""
        return (f"VehicleDynamics(x={self.x:.2f}m, y={self.y:.2f}m, "
                f"yaw={math.degrees(self.yaw):.1f}°, v={self.v:.2f}m/s)")


if __name__ == '__main__':
    # 单元测试
    print("=" * 60)
    print("车辆动力学模型单元测试")
    print("=" * 60)

    # 测试1：初始化
    print("\n[测试1] 初始化")
    vehicle = VehicleDynamics(x0=0, y0=0, yaw0=0, v0=0)
    print(f"  初始状态: {vehicle}")

    # 测试2：直线加速
    print("\n[测试2] 直线加速 (a=1 m/s², delta=0°, 5步)")
    for i in range(5):
        vehicle.update(a=1.0, delta=0.0, dt=0.05)
        print(f"  步骤 {i+1}: {vehicle}")

    # 测试3：转向
    print("\n[测试3] 左转 (a=0 m/s², delta=10°, 10步)")
    vehicle.reset(x0=0, y0=0, yaw0=0, v0=5.0)  # 初速度 5 m/s
    for i in range(10):
        vehicle.update(a=0.0, delta=10.0, dt=0.05)
        if i % 2 == 0:  # 每2步打印一次
            print(f"  步骤 {i+1}: {vehicle}")

    # 测试4：速度非负约束
    print("\n[测试4] 速度非负约束 (a=-10 m/s², 从v=1开始)")
    vehicle.reset(v0=1.0)
    vehicle.update(a=-10.0, delta=0.0, dt=0.2)
    print(f"  减速后: {vehicle}")
    print(f"  速度是否为非负: {vehicle.v >= 0}")

    # 测试5：角度归一化
    print("\n[测试5] 角度归一化")
    vehicle.reset(yaw0=math.pi * 1.5)  # 270°
    print(f"  输入 yaw = 1.5π = {math.degrees(math.pi * 1.5):.1f}°")
    print(f"  归一化后: yaw = {math.degrees(vehicle.yaw):.1f}°")

    print("\n" + "=" * 60)
    print("所有测试完成！")
    print("=" * 60)
