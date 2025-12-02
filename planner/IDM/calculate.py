#!/usr/bin/env python
# -*- coding: utf-8 -*-
#import lib
import math
import time

def Cal_Vector_length(vx, vy):
    return (vx ** 2 + vy ** 2) ** 0.5

def Vector_doc_product(v1x, v1y, v2x, v2y):
    return v1x * v2x + v1y * v2y

def Vector_cha_product(v1x, v1y, v2x, v2y):
    return v1x * v2y - v2x * v1y

def Xianduan_to_Vector(p1x, p1y, p2x, p2y):
    return p2x - p1x, p2y - p1y

def Caldis(x1, x2, y1, y2):
    return ((x1 - x2) ** 2 + (y1 - y2) ** 2) ** 0.5

def find_nearest_point(trajectory, pointx, pointy):
    min_dis0 = 10000
    near0 = 0
    for i in range(0, len(trajectory), 10):
        x, y = trajectory[i][0], trajectory[i][1]
        dis0 = ((x - pointx)**2 + (y - pointy)**2) ** 0.5
        if dis0 < min_dis0:
            min_dis0 = dis0
            near0 = i   
    st_i, en_i = max(near0 - 20, 0), min(len(trajectory), near0 + 20)
    min_distance = 10000 
    nearest_index = 0
    # st_i, en_i = 0, len(trajectory)
    for i in range(st_i, en_i, 1):
        x, y = trajectory[i][0], trajectory[i][1]
        distance = ((x - pointx)**2 + (y - pointy)**2) ** 0.5
        if distance < min_distance:
            min_distance = distance
            nearest_index = i
    return nearest_index

def calculate_path_length(trajectory, index):
    length = 0
    for i in range(index):
        prev_x, prev_y, _ = trajectory[i]
        curr_x, curr_y, _ = trajectory[i + 1]
        length += math.sqrt((curr_x - prev_x)**2 + (curr_y - prev_y)**2)
    return length

def perpendicular_distance(point1, point2, point3):
    # 将三个点按照13 12 23 生成向量
    v1x, v1y = Xianduan_to_Vector(point1[0], point1[1], point3[0], point3[1])
    v2x, v2y = Xianduan_to_Vector(point1[0], point1[1], point2[0], point2[1])
    # v3x, v3y = Xianduan_to_Vector(point2[0], point2[1], point3[0], point3[1])
    # 得到向量v1与v2，v2与v3的点乘结果
    v1_doc_v2 = Vector_doc_product(v1x, v1y, v2x, v2y)
    v1_cha_v2 = Vector_cha_product(v1x, v1y, v2x, v2y)
    # v2_doc_v3 = Vector_doc_product(v2x, v2y, v3x, v3y)

    if Cal_Vector_length(v1x, v1y) * Cal_Vector_length(v2x, v2y) < 0.000001:
        return 0
    v1_radians_v2 = math.acos(round(v1_doc_v2 / (Cal_Vector_length(v1x, v1y) * Cal_Vector_length(v2x, v2y)), 8))
    # 求中间点到 前后点连线的最小距离
    dis_point2_to_v1 = Cal_Vector_length(v2x, v2y) * math.sin(v1_radians_v2)
    if abs(v1_cha_v2) <= 0.001:
        return 0
    elif v1_cha_v2 > 0:
        return -1 * dis_point2_to_v1
    else:
        return dis_point2_to_v1

def XY2SL(trajectory, pointx, pointy):

    return 0, 0

def Trans_angle_to_heading(angle):
    heading = 450 - angle
    return heading

def CalculatePoint(heading, distance, x0, y0):
    headingRed = math.radians(heading)
    x = x0 + distance * math.cos(headingRed)
    y = y0 + distance * math.sin(headingRed)
    return [x, y]

def utm2localxy(origin_x, origin_y, origin_angle, point_x, point_y):
    """utm to origin local xy, 
    param: xy m
    param: angle deg east-0/north-90
    return new_x origin local x
    return new_y origin local y"""
    det_x = point_x - origin_x
    det_y = point_y - origin_y
    distance = math.sqrt(det_x ** 2 + det_y ** 2)
    angle_line = math.atan2(det_y, det_x) / math.pi * 180
    angle = -1 * (angle_line - origin_angle)
    new_x = distance * math.sin(angle * math.pi / 180)
    new_y = distance * math.cos(angle * math.pi / 180)
    return new_x, new_y

def XYToLonLat(ego, point):
    """car xy to lonlat"""
    R_e = 6378137.0
    R_f = 6356752.314245
    e_1 = math.sqrt(pow(R_e, 2) - pow(R_f, 2)) / R_e

    sin_lat1 = math.sin(ego[5] * math.pi / 180.0)
    cos_lat1 = math.cos(ego[5] * math.pi / 180.0)
    square_e = e_1 * e_1
    square_sin_lat1 = sin_lat1 * sin_lat1
    R_n = R_e / (math.sqrt(1 - square_e * square_sing_lat1))
    R_m = (R_n * (1 - square_e)) / (1 - square_e * square_sin_lat1)
    temp_angle = ego[2] * math.pi / 180
    c = math.cos(temp_angle)
    s = math.sin(temp_angle)
    gx = (point[0] * c + point[1] * s)
    gy = (point[1] * c - point[0] * s)

    lat = gy / math.pi * 180 / R_m + ego[5]
    lon = gx / math.pi * 180.0 / R_n / cos_lat1 + ego[4]
    return [lon, lat, point[2], point[3], point[4]]
