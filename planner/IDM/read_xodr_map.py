#!/usr/bin/env python
# -*- coding: utf-8 -*-
#import lib
import math
from utils.opendrive2discretenet import parse_opendrive
from typing import List, Tuple
from pyproj import Proj
import xml.etree.ElementTree as ET
import planner.IDM.calculate as CAL
import time
import numpy as np
from collections import deque

R_e = 6378137.0           # 椭球体长半轴
R_f = 6356752.314245      # 椭球体短半轴
e_1 = math.sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e   # 第一偏心率
square_e = e_1 * e_1

class read_map():
    def __init__(self, xodr_path,waypoints):
        self.first = True
        self.lon0 = 0
        self.lat0 = 0
        self.sin_lat1 = math.sin(math.radians(self.lat0))
        self.cos_lat1 = math.cos(math.radians(self.lat0))
        self.square_sin_lat1 = self.sin_lat1 * self.sin_lat1
        self.R_n = R_e / (math.sqrt(1 - square_e * self.square_sin_lat1))             # 卯酉面等效曲率半径(lon1, lat1)
        self.R_m = (self.R_n * (1 - square_e)) / (1 - square_e * self.square_sin_lat1)     # 子午面等效曲率半径(lon1, lat1)

        self.all_key_id = []
        self.all_uyxu_id = []
        self.all_line = []          # [[x, y, heading(deg), speed(km/h)], []]
        self.map = {}               # [{'mid' : [lon, lat], 'left' : [lon, lat], 'right' : [lon, lat]}, {}]
        self.all_line_xodr = []     # [[x, y, heading(deg), speed(km/h)], []]
        self.test_data = []
        self.all_line_pkhxhz = []
        self.all_line_jpdc = []
        self.all_line_jpdc2 = []

        self.release_line = 1

        self.xodr_path = xodr_path
        self.xodr_path2 = '/media/wanji/35cc35e0-b62c-4e3c-9a9d-2a596ca3bcdf1/work/2024/plugin/WJONSITE-20241114-1901-tojl/xishatun_open drive_v0.1_20241204_20241205051709A004.xodr'
        print('map reading -----')
        time1 = time.time()
        try:
            self.calmap(self.xodr_path)
        except:
            self.calmap(self.xodr_path2)

        # print(self.map['273.0.-1.-1'])
        time2 = time.time()
        print("read_map_time = ", time2 - time1)
        # print(test_date[0])
        self.cal_earth()

    def cal_earth(self):
        self.sin_lat1 = math.sin(math.radians(self.lat0))
        self.cos_lat1 = math.cos(math.radians(self.lat0))
        self.square_sin_lat1 = self.sin_lat1 * self.sin_lat1
        self.R_n = R_e / (math.sqrt(1 - square_e * self.square_sin_lat1))             # 卯酉面等效曲率半径(lon1, lat1)
        self.R_m = (self.R_n * (1 - square_e)) / (1 - square_e * self.square_sin_lat1)     # 子午面等效曲率半径(lon1, lat1)

    def ll_to_xy(self, lon, lat):
        gx = math.radians(lon - self.lon0) * self.R_n * self.cos_lat1
        gy = math.radians(lat - self.lat0) * self.R_m
        return gx, gy

    def xy_to_ll(self, x, y):
        lat = y / 3.1415927 * 180 / self.R_m + self.lat0
        lon = x / 3.1415927 * 180 / self.R_n / self.cos_lat1 + self.lon0
        return lon, lat

    def Caldis(self, x1, x2, y1, y2):
        return ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5
    

    # calculate heading and speed
    def cal_head(self,gx,gy):

        if len(self.all_line_jpdc)==0:
            return 0
        else:
            gx_last = self.all_line_jpdc[-1][0]
            gy_last = self.all_line_jpdc[-1][1]

            heading = math.atan2(gy-gy_last,gx-gx_last)

            return heading

    # def calmap(self, path):
    #     """read xodr to lonlat"""
    #     # 打开并解析OpenDRIVE文件
    #     tree = ET.parse(path)
    #     root = tree.getroot()
    #     # 找到header元素
    #     header = root.find('header')
    #     # 找到geoReference元素
    #     geo_reference = header.find('geoReference')
    #     # 获取geoReference元素的文本内容
    #     proj_string = geo_reference.text
    #     # 打印投影信息
    #     proj_string = proj_string.replace(" +geoidgrids=egm96_15.gtx", "")
    #     # 定义投影坐标系
    #     projection = Proj(proj_string)
    #     # 读xodr
    #     road_info = parse_opendrive(path)  # 局部坐标xy

    #     self.map = {}
    #     for i in road_info.discretelanes:
    #         temp_dic = {'mid' : [], 'predecessor': i.predecessor, 'successor': i.successor, 'left' : i.leftlane, 'right' : i.rightlane}
    #         if self.first == True and len(i.center_vertices) > 0:
    #             self.lon0, self.lat0, self.first = i.center_vertices[0][0], i.center_vertices[0][1], False
    #             self.cal_earth()
    #         for j in i.center_vertices:
    #             gx, gy = self.ll_to_xy(j[0], j[1])
    #             temp_dic['mid'].append([j[0], j[1], gx, gy])
    #         self.map[i.lane_id] = temp_dic
    #     print("maplen = ", len(self.map))

    def calmap(self, path):
        """read xodr to lonlat"""
        # 打开并解析OpenDRIVE文件
        tree = ET.parse(path)
        root = tree.getroot()
        # 找到header元素
        header = root.find('header')
        # 找到geoReference元素
        geo_reference = header.find('geoReference')
        # 获取geoReference元素的文本内容
        proj_string = geo_reference.text
        # 打印投影信息
        proj_string = proj_string.replace(" +geoidgrids=egm96_15.gtx", "")
        # 定义投影坐标系
        projection = Proj(proj_string)
        # 读xodr
        road_info = parse_opendrive(path)  # 局部坐标xy

        self.map = {}
        self.all_line_jpdc = []  # 清空之前的填充内容
        for i in road_info.discretelanes:
            temp_dic = {'mid': [], 'predecessor': i.predecessor, 'successor': i.successor, 'left': i.leftlane, 'right': i.rightlane}
            if self.first == True and len(i.center_vertices) > 0:
                self.lon0, self.lat0, self.first = i.center_vertices[0][0], i.center_vertices[0][1], False
                self.cal_earth()
            for j in i.center_vertices:
                gx, gy = self.ll_to_xy(j[0], j[1])
                temp_dic['mid'].append([j[0], j[1], gx, gy])
                heading = self.cal_head(gx,gy)
                self.all_line_jpdc.append([j[0], j[1],heading,gx, gy])  
            self.map[i.lane_id] = temp_dic
        print("maplen = ", len(self.map))
        np.save('/home/pji/algorithm_demo/lines.npy', np.array(self.all_line_jpdc))
        print('saved mid lines')


    # def cal_grjm_id(self, grjm_i_x, grjm_i_y):
    #     dis_min = 10000
    #     mubn_id = ''
    #     # mubn_ludr = {}
    #     for id, ludr in self.map.items():
    #         for ludr_dm in ludr['mid']:
    #             dis = self.Caldis(grjm_i_x, ludr_dm[2], grjm_i_y, ludr_dm[3])
    #             if dis < 0.1:
    #                 # print("id = ", id)
    #                 return id
    #             if dis < dis_min:
    #                 mubn_id = id
    #                 dis_min = dis
    #                 # mubn_ludr = ludr
    #     # print("mubn_id = ", mubn_id)
    #     return mubn_id



    # def a(self, all_grjm0, use_xodr_flag):

    #     if len(all_grjm0) > 0 and self.release_line == 0:
    #         self.release_line = 1
        
    #     if self.release_line == 1 and len(self.all_line_jpdc) > 0:
    #         return self.all_line_jpdc
    #     elif self.release_line == 0 and len(self.all_line_jpdc) > 0:
    #         return []

    #     all_grjm = []

    #     if use_xodr_flag == 1 or use_xodr_flag == 3 or use_xodr_flag == 4:
    #         all_grjm = all_grjm0
           
    #     if self.release_line == 1: 
    #         return self.all_line_jpdc
    #     else:
    #         return []

    def a(self):

        return self.all_line_jpdc





