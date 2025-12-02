#!/usr/bin/env python
# -*- coding: utf-8 -*-

import copy
import time
import pickle
# import matplotlib.pyplot as plt
import numpy as np
import networkx as nx
from scipy.spatial import KDTree
from planner.IDM.quintic_polynomial import QuinticCurve
# import bisect
from pyproj import Proj



import configparser
import os
config = configparser.ConfigParser()
config.read('config.ini', encoding='utf-8')
zone_num = config.getint('settings', 'zone_num')




lonlat2xy = Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')

lane_type_list = ['none', 'broken', 'broken broken', 'solid', 'solid solid']
lane_color_list = ['none', 'white', 'yellow']
# 换道距离惩罚
cl_dist_punish=10
#换道的车道最小长度要求
min_cl_length=0
def build_lane_graph_from_dict(all_data_dict):
    """
    构建车道的有向图，考虑车道线类型和颜色对换道的影响。
    :param all_data_dict: 包含所有车道数据的字典，键为lane_id，值为车道属性字典。
    :return: 有向图 G。
    """
    G = nx.DiGraph()
    
    for lane_id, lane_data in all_data_dict.items():
        G.add_node(lane_id, 
                   center_vertices=lane_data['center_vertices'],
                   length=lane_data['length'],
                   left_color=lane_data['left_color'],
                   right_color=lane_data['right_color'],
                   left_type=lane_data['left_type'],
                   right_type=lane_data['right_type'])
        
        # 添加后继车道的边
        successor = lane_data['connect']['successor']
        if successor:
            for succ in successor:
                G.add_edge(lane_id, succ, 
                        action='successor', 
                        cost=lane_data['length'])
        
        # 添加左换道的边（需满足以下条件）
        left_lane = lane_data['connect']['left']
        if isinstance(left_lane, list) and lane_data['length'] > min_cl_length:
            # 获取左侧车道线的类型和颜色
            left_type = lane_type_list[lane_data['left_type']]
            left_color = lane_color_list[lane_data['left_color']]
            
            # 判断是否允许左换道（虚线允许换道，实线不允许）
            if 'broken' in left_type:  # 包括 'broken' 和 'broken broken'
                G.add_edge(lane_id, left_lane[0], 
                           action='left_change', 
                           cost=cl_dist_punish,  # 换道惩罚
                           line_type=left_type,
                           line_color=left_color)
        
        # 添加右换道的边（需满足以下条件）
        right_lane = lane_data['connect']['right']
        if isinstance(right_lane, list) and lane_data['length'] > min_cl_length:
            # 获取右侧车道线的类型和颜色
            right_type = lane_type_list[lane_data['right_type']]
            right_color = lane_color_list[lane_data['right_color']]
            
            # 判断是否允许右换道
            if 'broken' in right_type:
                G.add_edge(lane_id, right_lane[0], 
                           action='right_change', 
                           cost=cl_dist_punish,
                           line_type=right_type,
                           line_color=right_color)
    
    return G

def find_nearest_lane(query_point, kdtree, lane_indices, max_dist=10):
    """
    查找最近的车道ID
    :param query_point: 查询点坐标 [lon, lat]
    :param kdtree: 预处理好的KDTree
    :param lane_indices: 对应的车道ID数组
    :param max_dist: 最大允许匹配距离（单位：经纬度）
    :return: (nearest_lane_id, min_dist)
    :raises: ValueError 当最近距离超过阈值时
    """

    min_dist, nearest_idx = kdtree.query(query_point)
    nearest_lane_id = lane_indices[nearest_idx]

    if min_dist > max_dist:
        raise ValueError(f"未找到有效车道，最近距离 {min_dist:.6f} 超过阈值 {max_dist}")

    return nearest_lane_id, min_dist


def astar_path(graph, paths_points, start_lane_id, end_lane_id):
    """
    使用 A* 算法寻找最优路径。
    :param graph: 车道有向图。
    :param discretelanes: 车道元组。
    :param start_lane: 起始车道 ID。
    :param end_lane: 终止车道 ID。
    :return: 最优路径（车道 ID 列表），或 None 如果无路径。
    """

    def heuristic(u, v):
        """直接返回当前点到终点的欧几里得距离（米）"""
        current_point = paths_points[u][0]
        end_point = paths_points[end_lane_id][0]
        return np.linalg.norm(current_point - end_point)  # 单位：米

    try:
        path = nx.astar_path(graph, source=start_lane_id, target=end_lane_id,
                             heuristic=heuristic, weight='cost')
        total_cost = nx.astar_path_length(graph, source=start_lane_id, target=end_lane_id,
                                          heuristic=heuristic, weight='cost')
        return path, total_cost
    except nx.NetworkXNoPath:
        print(start_lane_id,"->",end_lane_id,"全局规划无解，请检查！！！")
        return None, None

def get_point_in_line(point, line):
    # point:np.array([2,])
    # line:np.array([n,2])
    distances = np.linalg.norm(line - point, axis=1)
    return np.argmin(distances), min(distances)


def global_planning(graph, start_lane_id, end_lane_id, paths_points):
    if start_lane_id != end_lane_id:
        lane_id_path, total_cost = astar_path(graph, paths_points, start_lane_id, end_lane_id)
        return lane_id_path, total_cost
    else:
        return [start_lane_id], 0  # 同一车道不计算cost


def build_lane_kdtree(lane_centerline_dict):
    """
    预处理车道数据，构建KDTree加速查询
    :param lane_centerline_dict: {lane_id: (n,2)的坐标array}
    :return: (KDTree, lane_indices) 树对象和对应的车道ID数组
    """
    all_points = []
    lane_indices = []

    for lane_id, points in lane_centerline_dict.items():
        all_points.append(points)
        lane_indices.extend([lane_id] * len(points))

    points_array = np.vstack(all_points)
    return KDTree(points_array), np.array(lane_indices)

def local_planning(start_point, end_point, global_paths_ids, paths_points):


    # 设定关键参数
    NUM_SMOOTH = 20

    # 记录不太行的车道id
    del_ids = []

    # 进行初始定位
    init_paths_points = paths_points[global_paths_ids[0]]
    init_distances = np.linalg.norm(init_paths_points - start_point, axis=1)
    assert min(init_distances) <= 1.0
    init_closest_idx = np.argmin(init_distances)
    if init_closest_idx == len(init_distances) - 1:
        global_paths_ids.pop(0)
        local_paths_points = paths_points[global_paths_ids[0]]
    else:
        local_paths_points = init_paths_points[init_closest_idx + 1:]
        # edited by CQ
        if len(local_paths_points) == 1:
                local_paths_points = init_paths_points[-2:]

    num_points = [0, len(local_paths_points)]
    print("--------------------")
    print(start_point,end_point,global_paths_ids)

    # 进行末端定位
    
    last_paths_points = paths_points[global_paths_ids[-1]]
    last_distances = np.linalg.norm(last_paths_points - end_point, axis=1)
    last_closest_idx = np.argmin(last_distances)
    last_paths_points = last_paths_points[:max(last_closest_idx,1)]

    if len(global_paths_ids) == 1:
        local_paths_points = init_paths_points[init_closest_idx + 1: last_closest_idx]
        return [0, len(local_paths_points)], local_paths_points, del_ids

    # 针对重叠区域进行优化
    for i in range(1, len(global_paths_ids)):
        next_lane_id = global_paths_ids[i]  # 下一车道的id
        if i == len(global_paths_ids) - 1:
            next_lane_points = last_paths_points
        else:
            next_lane_points = paths_points[next_lane_id]  # 下一车道的点
        now_last_point = local_paths_points[-1]  # 当前车道的最后一个点

        next_first_point = next_lane_points[0]  # 下一车道的第一个点

        if np.linalg.norm(now_last_point - next_first_point) < 0.3:
            if np.dot(now_last_point - local_paths_points[-2], next_first_point - now_last_point) >= 0:  # 判定为车道完美相接
                local_paths_points = np.vstack((local_paths_points, next_lane_points))
            else:
                local_paths_points = np.vstack((local_paths_points, next_lane_points[1:]))
            num_points.append(len(local_paths_points))
        else:
            # 寻找当前车道最后一点 到 下条车道的最近点的id
            nowlast2next_id = np.argmin(np.linalg.norm(now_last_point - next_lane_points, axis=1))
            if nowlast2next_id == 0:  # 如果是下条车道的第一个点
                center_point = (now_last_point + next_first_point) / 2
            else:
                # 寻找下条车道第一个点 到 当前车道的最近点的id
                nextfirst2now_id = np.argmin(
                    np.linalg.norm(next_first_point - local_paths_points[num_points[-2]:], axis=1))
                if nextfirst2now_id == 0:
                    center_point = (local_paths_points[num_points[-2]] + next_lane_points[nowlast2next_id]) / 2
                else:
                    center_point = (now_last_point + next_first_point) / 2

            # 向前寻找控制点
            dist_A = np.linalg.norm(local_paths_points[num_points[-2]:] - center_point, axis=1)
            nearest_idx_A = np.argmin(dist_A) + num_points[-2]
            control_idx_A = max(nearest_idx_A - NUM_SMOOTH, 0)
            control_A = local_paths_points[control_idx_A]

            # 向后寻找控制点
            dist_B = np.linalg.norm(next_lane_points - center_point, axis=1)
            nearest_idx_B = np.argmin(dist_B)
            control_idx_B = min(nearest_idx_B + NUM_SMOOTH, len(next_lane_points) - 1)
            control_B = next_lane_points[control_idx_B]

            if (control_idx_B - nearest_idx_B) + (nearest_idx_A - control_idx_A) < 12:
                del_ids.append(i)
                continue

            # 根据控制点使用多项式曲线进行规划
            sx, sy = control_A
            gx, gy = control_B
            syaw = np.arctan2(local_paths_points[control_idx_A + 1][1] - control_A[1],
                              local_paths_points[control_idx_A + 1][0] - control_A[0])
            gyaw = np.arctan2(control_B[1] - next_lane_points[control_idx_B - 1][1],
                              control_B[0] - next_lane_points[control_idx_B - 1][0])
            con_points = QuinticCurve(sx, sy, syaw, gx, gy, gyaw)

            # 添加过渡曲线的点
            num_points[-1] += int(len(con_points) / 2 - (len(local_paths_points) - control_idx_A + 1))
            local_paths_points = np.vstack((local_paths_points[:control_idx_A], con_points))
            local_paths_points = np.vstack((local_paths_points, next_lane_points[control_idx_B + 1:]))
            num_points.append(len(local_paths_points))

    return num_points, local_paths_points, del_ids


def local_planning1(start_point, end_point, global_paths_ids, paths_points):
    # 设定关键参数
    NUM_SMOOTH = 14

    # 记录不太行的车道id
    del_ids = []

    # 进行初始定位
    init_paths_points = paths_points[global_paths_ids[0]]
    init_distances = np.linalg.norm(init_paths_points - start_point, axis=1)
    init_closest_idx = np.argmin(init_distances)
    if init_closest_idx == len(init_distances) - 1:
        global_paths_ids.pop(0)
        local_paths_points = paths_points[global_paths_ids[0]]
    else:
        local_paths_points = init_paths_points[init_closest_idx + 1:]
    num_points = [0, len(local_paths_points)]

    # 进行末端定位
    last_paths_points = paths_points[global_paths_ids[-1]]
    last_distances = np.linalg.norm(last_paths_points - end_point, axis=1)
    last_closest_idx = np.argmin(last_distances)
    last_paths_points = last_paths_points[:last_closest_idx]

    if len(global_paths_ids) == 1:
        local_paths_points = init_paths_points[init_closest_idx + 1: last_closest_idx]
        return [0, len(local_paths_points)], local_paths_points, del_ids

    # 针对重叠区域进行优化
    for i in range(1, len(global_paths_ids)):
        next_lane_id = global_paths_ids[i]  # 下一车道的id
        if i == len(global_paths_ids) - 1:
            next_lane_points = last_paths_points
        else:
            next_lane_points = paths_points[next_lane_id]  # 下一车道的点
        now_last_point = local_paths_points[-1]  # 当前车道的最后一个点
        next_first_point = next_lane_points[0]  # 下一车道的第一个点

        if np.linalg.norm(now_last_point - next_first_point) < 0.3:
            if np.dot(now_last_point - local_paths_points[-2], next_first_point - now_last_point) >= 0:  # 判定为车道完美相接
                local_paths_points = np.vstack((local_paths_points, next_lane_points[1:]))
            else:
                local_paths_points = np.vstack((local_paths_points, next_lane_points[1:]))
            num_points.append(len(local_paths_points))
        else:
            # 寻找当前车道最后一点 到 下条车道的最近点的id
            nowlast2next_id = np.argmin(np.linalg.norm(now_last_point - next_lane_points, axis=1))
            if nowlast2next_id == 0:  # 如果是下条车道的第一个点
                center_point = (now_last_point + next_first_point) / 2
            else:
                # 寻找下条车道第一个点 到 当前车道的最近点的id
                nextfirst2now_id = np.argmin(
                    np.linalg.norm(next_first_point - local_paths_points[num_points[-2]:], axis=1))
                if nextfirst2now_id == 0:
                    center_point = (local_paths_points[num_points[-2]] + next_lane_points[nowlast2next_id]) / 2
                else:
                    center_point = (now_last_point + next_first_point) / 2

            # 向前寻找控制点
            dist_A = np.linalg.norm(local_paths_points[num_points[-2]:] - center_point, axis=1)
            nearest_idx_A = np.argmin(dist_A) + num_points[-2]
            control_idx_A = max(nearest_idx_A - NUM_SMOOTH, 0)
            control_A = local_paths_points[control_idx_A]

            # 向后寻找控制点
            dist_B = np.linalg.norm(next_lane_points - center_point, axis=1)
            nearest_idx_B = np.argmin(dist_B)
            control_idx_B = min(nearest_idx_B + NUM_SMOOTH, len(next_lane_points) - 1)
            control_B = next_lane_points[control_idx_B]

            if (control_idx_B - nearest_idx_B) + (nearest_idx_A - control_idx_A) < 12:
                del_ids.append(i)
                continue

            # 根据控制点使用多项式曲线进行规划
            sx, sy = control_A
            gx, gy = control_B
            syaw = np.arctan2(local_paths_points[control_idx_A + 1][1] - control_A[1],
                              local_paths_points[control_idx_A + 1][0] - control_A[0])
            gyaw = np.arctan2(control_B[1] - next_lane_points[control_idx_B - 1][1],
                              control_B[0] - next_lane_points[control_idx_B - 1][0])
            con_points = QuinticCurve(sx, sy, syaw, gx, gy, gyaw)

            # 添加过渡曲线的点
            num_points[-1] += int(len(con_points) / 2 - (len(local_paths_points) - control_idx_A + 1))
            local_paths_points = np.vstack((local_paths_points[:control_idx_A], con_points))
            local_paths_points = np.vstack((local_paths_points, next_lane_points[control_idx_B + 1:]))
            num_points.append(len(local_paths_points))

    return num_points, local_paths_points, del_ids