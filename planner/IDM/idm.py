#!/usr/bin/env python
# -*- coding: utf-8 -*-
import pickle
import math
from utils.observation import Observation
# from utils.decrypt_utils import decrypt_to_memory
from pyproj import Proj
import time
import copy
# import matplotlib.pyplot as plt
import numpy as np
from planner.IDM.tools import find_nearest_lane, global_planning, build_lane_kdtree, local_planning, \
    build_lane_graph_from_dict, get_point_in_line
from planner.plannerBase import PlannerBase

import configparser
import os
config = configparser.ConfigParser()
config.read('config.ini', encoding='utf-8')
zone_num = config.getint('settings', 'zone_num')
pkl_path = config.get('settings', 'pkl_path')


max_speed = config.getfloat('settings', 'max_speed')
max_a = config.getfloat('settings', 'max_a')
min_a = config.getfloat('settings', 'min_a')
ka = config.getfloat('settings', 'ka') 
max_j = config.getfloat('settings', 'max_j')

ay_max = config.getfloat('settings', 'max_ay')
k_base = config.getfloat('settings', 'k_base')
k_yaw = config.getfloat('settings', 'k_yaw')
max_ey = config.getfloat('settings', 'max_ey')
kfr = config.getfloat('settings', 'kfr')

obj_stop_v = config.getfloat('settings', 'obj_stop_v')
t_static = config.getfloat('settings', 't_static')
t_lock = config.getfloat('settings', 't_lock')

class IDM(PlannerBase):
    def __init__(self, scene_info={}):
        """idm模型简化"""
        super().__init__()
        self.light = 0  # 转向灯，0-nan/1-right/2-left/4-double
        self.ego = {}  # [utmx, utmy, heading, speed, lon, lat]

        self.xodr_map = 0  # xodr轨迹有效标志位
        self.use_xodr_flag = 1  # 使用xodr标志位，0-not /1-use
        self.xodr_path = 'data/tjtest_A004.xodr'

        self.all_line = []

        self.route_flag = 0
        self.now_task = []

        self.now_act = [0, 0]

        self.ro = 1.0
        self.for_step = 15
        self.dismin = 8

        self.result_last = [0, 0]  # last output
        self.L = 3  # 轴距
        # -------------------------------------------------------------------------
        self.route = []  # 实时规划路径

        self.route0 = [] # 原始规划路径
        self.local_paths_points_list0 = []
        self.global_paths_ids_list0 = []
        self.num_points_list0 = []

        self.now_idx = 0
        self.static_list = {} # 静止障碍物列表{'name':[障碍物x,障碍物y,对应路径上的idx,存在时刻数],...}

        # 直接加载数据
        # with open("data/lxk_lane_info.pkl", 'rb') as f:
        #     self.lanes_info = pickle.load(f)
        # with open("data/lxk_path_point.pkl", 'rb') as f:
        #     self.paths_points = pickle.load(f)
        # with open("data/all_map_data_dict.pkl", 'rb') as f:
        #     self.all_data_dict = pickle.load(f)

        with open(pkl_path, 'rb') as f:
            self.all_data_dict = pickle.load(f)

        # with open("data/all_map_data_dict_tongzhou.pkl", 'rb') as f:
        #     self.all_data_dict = pickle.load(f)
    
        all_data_dict = copy.deepcopy(self.all_data_dict)

        path_point = {}
        lonlat2xy = Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')
        for k in all_data_dict.keys():
            value = all_data_dict[k].pop('center_vertices')
            x, y = lonlat2xy(value[:, 0], value[:, 1])
            # zb = np.stack([x-328000,y-3463000], axis =1)
            zb = np.stack([x,y], axis =1)
            path_point[k] = zb
        self.lanes_info = all_data_dict
        self.paths_points = path_point

        
        # # 解密加载数据
        # password1 = "85dd77fb-e9ccbc69-fecc7d49-41ce665e-18790fe9-03d91ab8-3eb85e89-01ebf95e"
        # content = decrypt_to_memory("lxk_lane_info.pkl", "encrypted_data", password1)  # 返回的是二进制数据
        # self.lanes_info = pickle.loads(content)  # 反序列化为 Python 对象
        # content = decrypt_to_memory("lxk_path_point.pkl", "encrypted_data", password1)  # 返回的是二进制数据
        # self.paths_points = pickle.loads(content)  # 反序列化为 Python 对象
        # content = decrypt_to_memory("all_map_data_dict.pkl", "encrypted_data", password1)  # 返回的是二进制数据
        # self.all_data_dict = pickle.loads(content)  # 反序列化为 Python 对象

        # 构建车道有向图
        self.G = build_lane_graph_from_dict(self.all_data_dict)
        # 西区内部小路（停车场等）的车道连接删除(只删图结构连接不删车道保留可视化)
        inner_remove_roads = [185,388,382,396,406,371,369]
        for lane_id in self.all_data_dict.keys():
            if int(lane_id.split(".")[0]) in inner_remove_roads:
                self.G.remove_node(lane_id)
        
        self.kdtree, self.lane_indices = build_lane_kdtree(self.paths_points)
        print(self.paths_points[list(self.paths_points.keys())[0]][:5])

        self.lonlat2xy = Proj(proj='utm', zone=zone_num, ellps='WGS84', preserve_units='m')  # 西安 zone 49， 北京 zone 50
        # self.tz = np.array([-328000, -3463000])
        self.tz = np.array([-0, -0])


    def init(self, scenario_info):
        # self.now_task = self.get_start_end_msg()
        self.now_task = scenario_info

        self.route0 = self.init_route(self.now_task)  # 直接外部读入路径时注释
        # self.route0 = np.load('route_new10_st.pkl',allow_pickle=True)# 直接外部读入路径

        self.route0 = self.extend_route(self.route0)
        # np.save("0.npy",self.route)
        self.route0 = self.recal(self.route0)
        self.now_idx = 0

        # 原始规划路径更新到实时
        self.route = copy.deepcopy(self.route0)

        # print(self.route[:10])
        print('已经重新规划路径')

        self.bi_jing_dian = copy.deepcopy(self.now_task)
    
    
    def recal(self,route):
        # route = self.route
        det_idx = []
        last_x = 0
        last_y = 0
        for i in range(route.shape[0]):
            if abs(route[i,0] - last_x)< 0.01 and abs(route[i,1] - last_y)<0.01:
                det_idx.append(i)
            last_x = route[i,0]
            last_y = route[i,1]

        route_new = np.delete(route, det_idx, axis=0)

        return route_new

    def extend_route(self, route, num_points=10):
        # 向后扩展（使用最后两个点）
        # route = self.route0
        p_last1, p_last = route[-2], route[-1]
        dx_back, dy_back = p_last - p_last1
        back_points = [p_last + (i+1) * np.array([dx_back, dy_back]) for i in range(num_points)]
        
        # 向前扩展（使用前两个点）
        p_first, p_first1 = route[0], route[1]
        dx_front, dy_front = p_first - p_first1  # 注意方向相反
        front_points = [p_first + (i+1) * np.array([dx_front, dy_front]) for i in range(num_points)][::-1]  # 逆序保持时间顺序
        
        # 合并结果（前推点 + 原始路线[1:] + 后推点[:-1] 避免重复）
        route1 = np.vstack([front_points, route, back_points[:-1]])  # 去掉 back_points 的第一个点（避免重复）
        return route1

    def init_route(self, new_waypoint):
        """edited by lxk & cq"""
        start_end_msg = np.array(new_waypoint)
        print("qizhongdian:",start_end_msg)
        start_end_msg = np.array(self.lonlat2xy(start_end_msg[:, 0], start_end_msg[:, 1])).T + self.tz
        global_paths_ids = []
        all_parts_lane_id = []
        cost_list = []
        cl_dist_punish = 0
        self.local_paths_points_list = []
        self.num_points_list = []
        self.global_paths_ids_list = []
        for i in range(0, len(start_end_msg) - 1):
            # TODO.2 起始时进行全局路径规划
            # 输入起终点
            start_point = start_end_msg[i]
            end_point = start_end_msg[i + 1]


            # 起终点车道匹配
            print(start_point)
            start_lane_id, dist1 = find_nearest_lane(start_point, self.kdtree, self.lane_indices)
            end_lane_id, dist2 = find_nearest_lane(end_point, self.kdtree, self.lane_indices)

            # start_lane_tile = self.paths_points[start_lane_id][-1]
            # end_lane_head = self.paths_points[end_lane_id][0]
            # # 起点距离所在车道尾部过近/终点距离所在车道头部过近则禁止换道
            # if np.sqrt((start_lane_tile[0] - start_point[0])**2 + (start_lane_tile[1] - start_point[1])**2) < cl_dist_punish:
            #     left_right_lane_ids = (self.lanes_info[start_lane_id]['connect']['left'] or []) + (self.lanes_info[start_lane_id]['connect']['right'] or [])
            #     for lr_lane_id in left_right_lane_ids:
            #         if G1.has_edge(start_lane_id, lr_lane_id):
            #             G1.remove_edge(start_lane_id, lr_lane_id)
            # if np.sqrt((end_lane_head[0] - end_point[0])**2 + (end_lane_head[1] - end_point[1])**2) < cl_dist_punish:
            #     # print(np.sqrt((end_lane_head[0] - end_point[0])**2 + (end_lane_head[1] - end_point[1])**2))
            #     # print(lanes_info[end_lane_id]['connect'])
            #     left_right_lane_ids = (self.lanes_info[end_lane_id]['connect']['left'] or []) + (self.lanes_info[end_lane_id]['connect']['right'] or [])
            #     for lr_lane_id in left_right_lane_ids:
            #         # print(end_lane_id, lr_lane_id)
            #         if G1.has_edge(end_lane_id, lr_lane_id):
            #             G1.remove_edge(lr_lane_id, end_lane_id)

            # 全局路径规划，默认全局路径规划是有结果的
            global_paths_ids, total_cost = global_planning(self.G, start_lane_id, end_lane_id, self.paths_points)
            self.global_paths_ids_list.append(global_paths_ids)
            
            # TODO.3 局部路径规划
            num_points, local_paths_points, del_ids = local_planning(start_point, end_point, global_paths_ids, self.paths_points)
            self.local_paths_points_list.append(local_paths_points)
            self.num_points_list.append(num_points)
            for del_id in sorted(del_ids, reverse=True):
                del global_paths_ids[del_id]

        self.all_local_paths_points = np.vstack(self.local_paths_points_list)
        self.route0 = copy.deepcopy(self.all_local_paths_points)

        self.local_paths_points_list0 = copy.deepcopy(self.local_paths_points_list)
        self.global_paths_ids_list0 = copy.deepcopy(self.global_paths_ids_list)
        self.num_points_list0 = copy.deepcopy(self.num_points_list)

        return self.route0

    def get_start_end_msg(self):
        start_end_msg = [[121.20127304910925, 31.29174241711881, 0.0, 0, 0],
                         [121.20176094659794, 31.29131013847008, 0.0, 15, 1],
                         [121.20186986732615, 31.291388821967672, 0.0, 0, 0],
                         [121.2024762301429, 31.29186236089863, 0.0, 10, 1],
                         [121.20252395314239, 31.291900263101354, 0.0, 0, 0],
                         [121.20300399037235, 31.292287440425525, 0.0, 15, 1],
                         [121.2031028050536, 31.29236660287964, 0.0, 0, 0],
                         [121.20251103986018, 31.293053154465902, 0.0, 15, 1],
                         [121.2024706156724, 31.29304451862795, 0.0, 0, 0],
                         [121.20126406595641, 31.291918974309713, 0.0, 30, 1]]
        

        start_end_msg = [[121.2018199,   31.29096518,   0.,           0.,           0.        ],
                        [121.20145215,  31.29137251 ,  0. ,         25. ,          1.        ],
                        [121.20142183,  31.29142337 ,  0. ,          0. ,          0.        ],
                        [121.20147012,  31.29210465 ,  0. ,         25. ,          1.        ],
                        [121.20149033,  31.29213103 ,  0. ,          0. ,          0.        ],
                        [121.20203437,  31.29271732 ,  0. ,         25. ,          1.        ],
                        [121.20226176,  31.2926727  ,  0. ,          0. ,          0.        ],
                        [121.20299445,  31.29227976 ,  0. ,         25. ,          1.        ],
                        [121.20311684,  31.29237764 ,  0. ,          0. ,          0.        ],
                        [121.20324597,  31.29286844 ,  0. ,         25. ,          1.        ],
                        [121.20240493,  31.29302725 ,  0. ,          0. ,          0.        ],
                        [121.20148864,  31.29223179 ,  0. ,         25. ,          1.        ],
                        [121.20137579,  31.29208642 ,  0. ,          0. ,          0.        ],
                        [121.20125228,  31.29157641 ,  0. ,         25. ,          1.        ],
                        [121.20131179,  31.29140609 ,  0. ,          0. ,          0.        ],
                        [121.20213487,  31.29090808 ,  0. ,         25. ,          1.        ],
                        [121.20367829,  31.29246783 ,  0. ,          0. ,          0.        ],
                        [121.20245658,  31.29197367 ,  0. ,         15. ,          1.        ],
                        [121.20239987,  31.29192809 ,  0. ,          0. ,          0.        ],
                        [121.20242345,  31.29145359 ,  0. ,         25. ,          1.        ]]


        return start_end_msg

    def find_nearest_point(self, points, new_point,last_idx):
        """
        找到与新坐标最近的点的索引。

        参数:
        points (numpy.ndarray): 一个形状为 (n, 2) 的数组，表示 n 个点的坐标。
        new_point (list or numpy.ndarray): 一个包含两个元素的列表或数组，表示新坐标的 [x, y]。

        返回:
        int: 距离最近的点的索引。
        """
        # 将新坐标转换为 numpy 数组
        
        new_point = np.array(new_point)


        # 计算安全的切片范围
        start = max(last_idx - 20, 0)
        end   = min(last_idx + 20, points.shape[0])
        points1 = points[start:end]


        distances = np.linalg.norm(points1 - new_point, axis=1)
        local_idx = np.argmin(distances)

        # 距离过大则重新全局匹配
        if distances[local_idx] < 3:
            # 映射回原数组索引
            nearest_index = start + local_idx
        else:
            #全局匹配
            all_distances = np.linalg.norm(points - new_point, axis=1)
            nearest_index = np.argmin(all_distances)

        return nearest_index 

    def find_idx_dis(self, points, new_point):
        """
        找到与新坐标最近的点的索引。

        参数:
        points (numpy.ndarray): 一个形状为 (n, 2) 的数组，表示 n 个点的坐标。
        new_point (list or numpy.ndarray): 一个包含两个元素的列表或数组，表示新坐标的 [x, y]。

        返回:
        int: 距离最近的点的索引。
        """
        # 将新坐标转换为 numpy 数组
        new_point = np.array(new_point)

        # 计算每个点到新坐标的欧几里得距离
        distances = np.linalg.norm(points - new_point, axis=1)

        # 找到距离最近的点的索引
        nearest_index = np.argmin(distances)
        min_dis = distances[nearest_index]

        return nearest_index , min_dis        


    def cal_ful_occ(self, yaw, delta, x, y):
        occ = []
        yawk = math.radians(90 - yaw)  # rad
        delta = -math.radians(delta)  # rad
        xk = x + math.cos(yawk) * self.L * 0.4  # rear -> center
        yk = y + math.sin(yawk) * self.L * 0.4

        occ.append([xk, yk])

        for i in range(self.for_step):
            xk1 = xk + math.cos(yawk) * self.ro
            yk1 = yk + math.sin(yawk) * self.ro
            yawk1 = yawk + math.tan(delta) * self.ro / self.L

            xk = xk1
            yk = yk1
            yawk = yawk1

            occ.append([xk, yk])

        return occ

    def obs_avoidance(self, vref, occ, obj_list, static_id_list):

        # 1 collision assessment
        colli_list = []
        x_ego, y_ego = occ[0]

        for i in range(len(obj_list)):
            if obj_list[i][6] in static_id_list :
                break

            unsafe_dis = obj_list[i][3] / 2
            safe_dis = math.sqrt((obj_list[i][2] / 2) ** 2 + (obj_list[i][3] / 2) ** 2)

            # yaw_obs = math.radians(90 - obj_list[i][4])
            yaw_obs = math.pi / 2 - obj_list[i][4]
            L1 = obj_list[i][2] * 0.4
            x_obs = obj_list[i][0]  # + math.cos(yaw_obs)*L1
            y_obs = obj_list[i][1]  # + math.sin(yaw_obs)*L1

            for j in range(len(occ)):
                center_dis = math.sqrt((occ[j][0] - x_obs) ** 2 + (occ[j][1] - y_obs) ** 2)

                if center_dis > safe_dis + self.ro:
                    continue
                elif center_dis < unsafe_dis + self.ro:
                    colli_list.append(i)
                    break
                else:
                    sins = [math.sin(yaw_obs), -math.sin(yaw_obs), math.sin(yaw_obs), -math.sin(yaw_obs)]
                    coss = [math.sin(yaw_obs), math.sin(yaw_obs), -math.sin(yaw_obs), -math.sin(yaw_obs)]
                    for k in range(4):
                        x_edage = x_obs + safe_dis * coss[k]
                        y_edage = y_obs + safe_dis * sins[k]
                        edage_dis = math.sqrt((x_edage - occ[j][0]) ** 2 + (y_edage - occ[j][1]) ** 2)
                        if edage_dis > self.ro:
                            continue
                        else:
                            colli_list.append(i)
                            break

        if colli_list == []:
            new_v = vref

        else:
            min_dis = self.for_step * self.ro
            for i in colli_list:
                dis_now = math.sqrt((x_ego - obj_list[i][0]) ** 2 + (y_ego - obj_list[i][1]) ** 2)

                if dis_now < min_dis:
                    min_dis = dis_now
            # print('min_dis=',min_dis) # 前方最近的障碍物距离
            if min_dis <= self.dismin:
                new_v = 0
            else:
                new_v = vref * (min_dis - self.dismin) / (self.for_step * self.ro - self.dismin)

        return new_v

    def norm_angle(self, x, c='rad'):
        '''cenvert the angle to the range of -pi~pi'''

        if c == 'rad':
            if x > math.pi:
                x = x - 2 * math.pi
            elif x < -math.pi:
                x = x + 2 * math.pi
        elif c == 'deg':
            if x > 180:
                x = x - 360
            elif x < -180:
                x = x + 360
        else:
            print('angle unit err!')

        return x

    def curvature(self, idx):
        if idx < 1.1 or idx > len(self.route) - 2.1:
            return 0.0

        A = self.route[idx - 2]  # [x, y]
        B = self.route[idx]  # [x, y]
        C = self.route[idx + 2]  # [x, y]

        # 向量 BA 和 BC
        ba_x = A[0] - B[0]
        ba_y = A[1] - B[1]
        bc_x = C[0] - B[0]
        bc_y = C[1] - B[1]

        # 计算 |BA|, |BC|, |AC|
        len_ba = math.sqrt(ba_x * ba_x + ba_y * ba_y)
        len_bc = math.sqrt(bc_x * bc_x + bc_y * bc_y)
        len_ac = math.sqrt((A[0] - C[0]) ** 2 + (A[1] - C[1]) ** 2)

        # 防止除零
        if len_ba < 1e-8 or len_bc < 1e-8 or len_ac < 1e-8:
            return 0.0

        # 计算叉积 (BA x BC)，即平行四边形面积的2倍
        cross = abs(ba_x * bc_y - ba_y * bc_x)  # |BA x BC|，标量
        area_triangle = cross / 2.0  # 三角形面积

        # 曲率公式：kappa = 4 * area / (|AB| * |BC| * |AC|)
        # 注意：这里 area 是三角形面积，而公式中需要的是平行四边形面积的2倍 → 直接用 cross
        # 所以 total_area_in_formula = 2 * area_triangle = cross
        kappa = (4.0 * cross) / (len_ba * len_bc * len_ac + 1e-12)

        return kappa
    
    def curvature_new(self, idx):
        n = len(self.route)
        if idx < 2 or idx > n - 3:          # 需要左右各 2 个点
            return 0.0

        # 把 5 个点取出来
        p = [self.route[idx-2], self.route[idx-1], self.route[idx],
            self.route[idx+1], self.route[idx+2]]

        # 等距采样假设，步长 1
        # 5 点中心差分系数
        # 一阶导：(-p2 + 8p1 - 8p_1 + p_2)/(12h)
        # 二阶导：(-p2 + 16p1 - 30p0 + 16p_1 - p_2)/(12h^2)
        h = 1.0
        x = [pt[0] for pt in p]
        y = [pt[1] for pt in p]

        x1 = (-x[4] + 8*x[3] - 8*x[1] + x[0]) / (12*h)
        y1 = (-y[4] + 8*y[3] - 8*y[1] + y[0]) / (12*h)
        x2 = (-x[4] + 16*x[3] - 30*x[2] + 16*x[1] - x[0]) / (12*h*h)
        y2 = (-y[4] + 16*y[3] - 30*y[2] + 16*y[1] - y[0]) / (12*h*h)

        denom = (x1**2 + y1**2)**1.5
        if denom < 1e-12:
            return 0.0
        return abs(x1*y2 - y1*x2) / denom

    def project(self, px, py, idx):
        """
        edited by yzd
        把任意点 (px, py) 投影到轨迹上由 idx 和 idx+1 决定的折线段，
        返回：投影点坐标 (x_proj, y_proj) 以及该段的切线方向 yaw_seg
        """
        # 1. 取出当前折线段的两个端点
        curr_pt = self.route[idx]  # A
        next_pt = self.route[min(idx + 1, len(self.route) - 1)]  # B

        # 2. 计算向量 AB（从 A 指向 B）
        vec_AB = next_pt - curr_pt  # (Δx, Δy)

        # 3. 计算线段 AB 的长度
        seg_length = math.hypot(vec_AB[0], vec_AB[1])  # |AB|

        # 4. 如果线段过短（< 1 mm），直接返回 A 点
        if seg_length < 1e-3:
            return float(curr_pt[0]), float(curr_pt[1]), math.atan2(vec_AB[1], vec_AB[0])

        # 5. 计算向量 AP（从 A 指向待投影点 P）
        vec_AP = np.array([px - curr_pt[0],
                           py - curr_pt[1]])

        # 6. 计算 P 在线段 AB 上的投影比例 t
        #    t = (AP · AB) / |AB|²
        t = np.clip(np.dot(vec_AP, vec_AB) / (seg_length ** 2), 0.0, 1.0)

        # 7. 用 t 插值得到投影点坐标
        x_proj = curr_pt[0] + t * vec_AB[0]
        y_proj = curr_pt[1] + t * vec_AB[1]

        # 8. 计算线段 AB 的切线方向（航向角）
        yaw_seg = math.atan2(vec_AB[1], vec_AB[0])

        return float(x_proj), float(y_proj), yaw_seg

    def stanley(self, x_r, y_r, yaw, v):

        # k_base = 0.5  # Stanley 基础增益 0.3
        # k_yaw = 1 #

        # 前轮坐标
        x_f = x_r + self.L * math.cos(yaw)
        y_f = y_r + self.L * math.sin(yaw)

        # 最近索引
        idx = self.find_nearest_point(self.route, [x_f, y_f],self.now_idx)
        # self.now_idx = idx
        x_proj, y_proj, yaw_ref = self.project(x_f, y_f, idx)
        # kappa = self.curvature(idx)

        # 横向误差 e（带符号）
        dx = math.cos(yaw_ref)
        dy = math.sin(yaw_ref)
        e = (x_proj - x_f) * dy - (y_proj - y_f) * dx

        print(f'y_err = {e}')

        # max_ey = 1.0
        e = np.clip(e, -max_ey, max_ey) # 对横向误差进行限幅 0.8

        # 航向误差
        delta_yaw = self.norm_angle(yaw_ref - yaw, 'rad')


        delta = k_yaw*delta_yaw + math.atan2(-k_base * e, max(v, 0.1))
        
        return delta
    

    

    def check_static(self,ego_idx,obj_list,yaw_ego):
        '''检查当前路径上是否有持续静止的车辆，如果有就维护到障碍物列表中'''

        def nearest_point(target_point, points_list):
            """
            找到 points_list 中距离 target_point 最近的点。

            参数:
                target_point (tuple/list): 目标点坐标，如 (x, y) 或 [x, y]
                points_list (list of tuples/lists): 点的列表，如 [(x1,y1), (x2,y2), ...]

            返回:
                tuple: (min_distance: float, index: int)
                    最小距离 和 对应点在列表中的索引
                    如果列表为空，返回 (None, -1)
            """
            # if not points_list:
            #     return None, -1  # 空列表处理

            min_distance = float('inf')
            nearest_index = -1
            tx, ty = target_point  # 目标点坐标

            for idx, point in enumerate(points_list):
                px, py = point
                # 计算欧几里得距离的平方（避免开方提高效率）
                dist_squared = (px - tx) ** 2 + (py - ty) ** 2
                if dist_squared < min_distance:
                    min_distance = dist_squared
                    nearest_index = idx

            # 返回实际距离（开方）和索引
            return math.sqrt(min_distance), nearest_index


        future_path = self.route[ego_idx:ego_idx+200]

        for i in range(len(obj_list)):
            
            if  abs(obj_list[i][5]) < obj_stop_v: # speed < 0.2
                
                near_dis,near_idx = nearest_point((obj_list[i][0],obj_list[i][1]), future_path)
                if near_dis < 4.0: # on the route

                    # print(f'障碍物{obj_list[i][6]}速度{obj_list[i][5]}')

                    if obj_list[i][6] in self.static_list:
                        last_time = self.static_list[obj_list[i][6]][3]
                        self.static_list[obj_list[i][6]] = [obj_list[i][0],obj_list[i][1],near_idx+ego_idx,last_time+101,obj_list[i][4]]
                    else:
                        self.static_list[obj_list[i][6]] = [obj_list[i][0],obj_list[i][1],near_idx+ego_idx,101,obj_list[i][4]]
        
        static_id_list = []
        for key in self.static_list.copy():
            self.static_list[key][3] = self.static_list[key][3] - 100
            if self.static_list[key][3] < 1:
                self.static_list.pop(key,None)

            elif self.static_list[key][3] > 2:
                print(f'静止障碍物{key}出现{self.static_list[key][3]*0.05:.2f}秒')

            if key in self.static_list.keys():
                if self.static_list[key][3] > t_lock*20:
                    yaw_obs = self.static_list[key][3]

                    print('yaw_ego',yaw_ego,'yaw_obs','key',yaw_obs)
                    
                    if abs(yaw_ego - yaw_obs) % (2*math.pi) > math.radians(20):
                        static_id_list.append(key)

        return static_id_list

    def re_planning_with_static(self, near_idx):
        current_xy = self.route[near_idx]

        current_closest_idx, min_dist = get_point_in_line(current_xy, self.all_local_paths_points)
        scene_num_points = np.cumsum([len(p) for p in self.local_paths_points_list])
        scene_idx = np.searchsorted(scene_num_points, current_closest_idx, side='right')


        # 只关注静止超过2s的
        # t_static = 6

        static_objects = [obj for obj in self.static_list.values() if obj[3] > t_static*20]
        static_objects = sorted(static_objects, key=lambda x: x[2])
        static_objects = [np.array([x[0], x[1]]) for x in static_objects]
        print("current_xy:",current_xy,"static_objects:", static_objects)
        print("near_point",self.all_local_paths_points[current_closest_idx])
        # print("target_point",self.all_local_paths_points[current_closest_idx+10])


        # 从近到远遍历所有障碍物
        for point_idx in range(len(static_objects)):
            point = static_objects[point_idx]
            closest_idx, min_distance = get_point_in_line(point, self.local_paths_points_list[scene_idx])

            # TODO 若静止车边上车道堵住，则保持原规划(对测试场的2车道道路应该没问题)
            if min_distance <= 1.0:
                if point_idx + 1 <= len(static_objects) - 1:
                    next_closest_idx, next_min_distance = get_point_in_line(static_objects[point_idx+1], self.local_paths_points_list[scene_idx])
                    if next_closest_idx - closest_idx <= 8 and 1 < next_min_distance < 5:
                        break
                if point_idx >= 1:
                    last_closest_idx, last_min_distance = get_point_in_line(static_objects[point_idx-1], self.local_paths_points_list[scene_idx])
                    if closest_idx - last_closest_idx <= 8 and 1 < last_min_distance < 5:
                        break
    

            if min_distance <= 1.0:
                broken_xy = point.copy()
                print("------规划轨迹上存在障碍物:", point)
                # 索引
                current_closest_idx, _ = get_point_in_line(current_xy, self.local_paths_points_list[scene_idx])
                broken_closest_idx, _ = get_point_in_line(broken_xy, self.local_paths_points_list[scene_idx])
                if broken_closest_idx <= current_closest_idx:
                    continue

                left_test = False
                right_test = False
                total_cost = 999999
                left_lane_id = right_lane_id = ''
                
                
                # 获得当前车所在车道以及该点坐标
                lane_idx = np.searchsorted(self.num_points_list[scene_idx], current_closest_idx, side='right')
                current_lane_id = self.global_paths_ids_list[scene_idx][lane_idx-1]
                # 获得当前场景此车走过的点
                # through_points = self.local_paths_points_list[scene_idx][:self.num_points_list[scene_idx-1]]

                # 获得故障车所在车道以及其可能存在的左右车道
                lane_idx = np.searchsorted(self.num_points_list[scene_idx], broken_closest_idx, side='right')
                broken_lane_id = self.global_paths_ids_list[scene_idx][lane_idx-1]
                left_lane_id = self.all_data_dict[broken_lane_id]["left_lane"]
                right_lane_id = self.all_data_dict[broken_lane_id]["right_lane"]
                
                if left_lane_id:
                    lid = left_lane_id
                    try:
                        print("尝试左侧规划避障:", end='')
                        new_point = self.all_data_dict[lid]["center_vertices_utm"][broken_closest_idx-self.num_points_list[scene_idx][lane_idx-1]]
                        # 左边点做全局路径规划
                        new_global_paths_ids1, new_total_cost1 = global_planning(self.G, current_lane_id, lid, self.paths_points)
                        new_global_paths_ids2, new_total_cost2 = global_planning(self.G, lid, self.global_paths_ids_list[scene_idx][-1], self.paths_points)
                        # 局部路径规划
                        new_num_points1, new_local_paths_points1, _ = local_planning(current_xy, new_point, new_global_paths_ids1, self.paths_points)
                        new_num_points2, new_local_paths_points2, _ = local_planning(new_point, self.local_paths_points_list[scene_idx][-1], new_global_paths_ids2, self.paths_points)
                        
                        new_num_points = [new_num_points1,new_num_points2]
                        new_local_paths_points = [new_local_paths_points1,new_local_paths_points2]
                        new_global_paths_ids = [new_global_paths_ids1, new_global_paths_ids2]
                        print("左侧规划避障成功，新增途径点:", new_point)
                        left_test = True
                        new_total_cost = new_total_cost1 + new_total_cost2
                    except:
                        print("左侧规划避障失败")

                if right_lane_id:
                    lid = right_lane_id
                    try:
                        print("尝试右侧规划避障:", end='')
                        new_point = self.all_data_dict[lid]["center_vertices_utm"][broken_closest_idx-self.num_points_list[scene_idx][lane_idx-1]]
                        # 右边点做全局路径规划
                        new_global_paths_ids1, new_total_cost1 = global_planning(self.G, current_lane_id, lid, self.paths_points)
                        new_global_paths_ids2, new_total_cost2 = global_planning(self.G, lid, self.global_paths_ids_list[scene_idx][-1], self.paths_points)
                        # 若右侧点全局规划出的轨迹cost更小则选右侧
                        if new_total_cost1 + new_total_cost2 < total_cost:
                            # 局部路径规划
                            new_num_points1, new_local_paths_points1, _ = local_planning(current_xy, new_point, new_global_paths_ids1, self.paths_points)
                            new_num_points2, new_local_paths_points2, _ = local_planning(new_point, self.local_paths_points_list[scene_idx][-1], new_global_paths_ids2, self.paths_points)
                            new_num_points = [new_num_points1,new_num_points2]
                            new_local_paths_points = [new_local_paths_points1,new_local_paths_points2]
                            new_global_paths_ids = [new_global_paths_ids1, new_global_paths_ids2]
                            print("右侧规划避障成功，新增途径点:", new_point)
                            right_test = True
                            new_total_cost = new_total_cost1 + new_total_cost2
                        else:
                            print("右侧规划避障弱于左侧，按照左侧规划避障执行")
                    except:
                        print("右侧规划避障失败")
                if not left_test and not right_test: # 左右都失败则直接按原轨迹行驶
                    print("规划避障均失败，按照最后规划的轨迹行驶")
                    break
                if new_total_cost > 200:
                    break
                # 更新列表
                self.num_points_list[scene_idx:scene_idx+1] = new_num_points
                self.local_paths_points_list[scene_idx:scene_idx+1] = new_local_paths_points
                self.global_paths_ids_list[scene_idx:scene_idx+1] = new_global_paths_ids
                current_xy = new_point.copy()
                scene_idx += 1
        
        self.all_local_paths_points = np.vstack(self.local_paths_points_list)
        self.route = copy.deepcopy(self.all_local_paths_points)
        self.route = self.extend_route(self.route) #前后各加10个点
        self.route = self.recal(self.route)
        # np.save("1.npy",self.route)


    def traffic_stop(self,route,now_idx,tf_light):
        stop_idx_list = []
        for id, data in tf_light.items():
            if data[0] == 3 or data[0] == 7: 
                # 3-red, 7-yellow, 4-green
                x_temp, y_temp = self.lonlat2xy(data[1],data[2])
                idx, dis = self.find_idx_dis(route, [x_temp, y_temp])
                if dis < 2:
                    if idx > now_idx - 5:
                        stop_idx_list.append(idx)

        if len(stop_idx_list) == 0:
            stop_idx = route.shape[0]
        else:
            stop_idx = min(stop_idx_list)
            
        
        return stop_idx

    def act(self, observation: Observation, trafficlight):

        if len(self.route) == 0:
            return [0, 0, 0]

        
        x_ego_r = observation.ego_info.x
        y_ego_r = observation.ego_info.y
        yaw_ego = observation.ego_info.yaw
        v_ego = observation.ego_info.v
        yaw_ego_rad = math.radians(90 - yaw_ego)
        near_idx = self.find_nearest_point(self.route, [x_ego_r, y_ego_r],self.now_idx)
        self.now_idx = near_idx
        print('now_idx = ',self.now_idx)

        stop_idx = self.traffic_stop(self.route,near_idx,trafficlight)
        print('stop_idx = ',stop_idx)       

        ref_speed = max_speed # 4

        # 停车
        if near_idx > stop_idx - 10:
            ref_speed = 0
        elif near_idx > stop_idx - 20:
            ref_speed = ref_speed * ((stop_idx - near_idx - 10) / 10)

        # 加载背景要素状态信息
        obj_list = []
        for obj_type in observation.object_info:
            for obj_name, obj_info in observation.object_info[obj_type].items():
                obj_list.append(
                    [obj_info.x, obj_info.y, obj_info.length, obj_info.width, obj_info.yaw, obj_info.v, obj_name])
        # [0-x, 1-y, 2-长, 3-宽，4-航向角, 5-速度, 6-名称]

        # 故障车也加上
        # print('observation.broken_vehicle',observation.broken_vehicle)
        
        for obj_name, obj_info in observation.broken_vehicle.items():
                obj_list.append(
                    [obj_info.x, obj_info.y, obj_info.length, obj_info.width, obj_info.yaw, 0, obj_name])

        occ = self.cal_ful_occ(yaw_ego, self.now_act[1], x_ego_r, y_ego_r)

        static_id_list = self.check_static(near_idx,obj_list,yaw_ego_rad)
        ref_speed = self.obs_avoidance(ref_speed, occ, obj_list, static_id_list)
        

        self.re_planning_with_static(near_idx)


        # ka = 1

        # stanley
        result_r = -math.degrees(self.stanley(x_ego_r, y_ego_r, yaw_ego_rad, v_ego))

        if result_r > 30:
            result_r = 30
        elif result_r < -30:
            result_r = -30

        # filte the trun angle
        # filter factor kf = 0.7 , more big more smooth
        # kfr = 0.6
        result_r = result_r * (1 - kfr) + self.result_last[1] * kfr
        self.result_last[1] = result_r

        # print('now_ego',[observation.ego_info.x,observation.ego_info.y])
        # print('ref_point',[ref_x,ref_y])

        x_ego_f = x_ego_r + math.cos(yaw_ego_rad) * self.L
        y_ego_f = y_ego_r + math.sin(yaw_ego_rad) * self.L
        near_idx_f = self.find_nearest_point(self.route, [x_ego_f, y_ego_f],self.now_idx)
        # self.now_idx = near_idx

        # ay_max = 1.8 # 1.6
        kappa_r = self.curvature(near_idx)  # hou
        if near_idx > 0:
            kappa_r1 = self.curvature(near_idx - 1)
        else:
            kappa_r1 = kappa_r

        if near_idx < self.route.shape[0] - 1:
            kappa_r2 = self.curvature(near_idx + 1)
        else:
            kappa_r2 = kappa_r

        kappa_f = self.curvature(near_idx_f)  # qian

        if near_idx_f > 0:
            kappa_f1 = self.curvature(near_idx_f - 1)
        else:
            kappa_f1 = kappa_r

        if near_idx_f < self.route.shape[0] - 2:
            kappa_f2 = self.curvature(near_idx_f + 2)
        else:
            kappa_f2 = kappa_f

        max_turn_speed = math.sqrt(ay_max / min([max([kappa_f, kappa_r, kappa_f1, kappa_f2, kappa_r1, kappa_r2,1e-6]),1]))
        print('max_turn_speed = ',max_turn_speed,'ref_speed=',ref_speed)
        ref_speed = np.clip(ref_speed, 0, max_turn_speed)

        result_a = (ref_speed - v_ego) * ka

        # limit acc bound
        if result_a > max_a:
            result_a = max_a
        elif result_a < min_a:
            result_a = min_a

        # limit acc change
        res_j = (result_a - self.now_act[0]) / 0.05
        if res_j > max_j:
            result_a = self.now_act[0] + max_j*0.05
        elif res_j < -max_j:
            result_a = self.now_act[0] - max_j*0.05


        self.now_act = [result_a, result_r]
        trunlight = (near_idx // 20) % 4  # 转向灯四个输出值用于测试

        return [result_a, result_r,trunlight]
