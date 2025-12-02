import os 
from pyproj import Proj
from planner.IDM.idm import IDM
from utils.observation import Observation, ObjectStatus
from demo.DemoSenarioDict import DemoSenarioDict
from demo.RosMsg import RosMsg
import time
import copy
import math

import configparser
import os
config = configparser.ConfigParser()
config.read('config.ini', encoding='utf-8')
zone_num = config.getint('settings', 'zone_num')


target_period = 0.05

"""
ego_list = [x(ref0)@0, y@1, v@2, yaw@3, length@4, width@5]
obj_list = [ [x(car)@0, y(car)@1, v@2, yaw@3, length@4, width@5, type@6, s(ref)@7, l@8], ... ]
"""

def UpdateObs(ego, obss, bobs):
    """更新每帧背景信息"""
    # print('obs msg :',obss)

    lonlat2xy = Proj(proj='utm',zone=zone_num,ellps='WGS84', preserve_units='m')  # 西安 zone 49， 北京 zone 50
    observation = Observation()
    # 更新主车
    # use lonlat 2 utm
    ego_x, ego_y = lonlat2xy(ego[1], ego[2], inverse=False)
    observation.ego_info.x = ego_x# - 328000
    observation.ego_info.y = ego_y# - 3463000
    observation.ego_info.lon = ego[1]
    observation.ego_info.lat = ego[2]
    observation.ego_info.v = ego[3]
    observation.ego_info.a = ego[4]
    observation.ego_info.yaw = ego[5]
    observation.ego_info.width = 2
    observation.ego_info.length = 5

    # speedN = ego[6]
    # speedE = ego[7]
    # yaw = math.atan2(speedN,speedE)
    # head = math.radians(90-ego[5])
    # beta = yaw - head - 2*math.pi # they are same

    # print(f'now_speed = {ego[3]},now_head = {head},now_yaw = {yaw},now_beta = {beta}')

    # 更新从车
    observation.erase_object_info()
    for type, one_obs in obss.items():
        for id, msg in one_obs.items():
            # time match
            now_time = time.time()
            if type in observation.object_info.keys():
                obj_name = str(id)
                if obj_name not in observation.object_info[type].keys():
                    observation.object_info[type][obj_name] = ObjectStatus()
                observation.object_info[type][obj_name].x , observation.object_info[type][obj_name].y = lonlat2xy(msg['lon'], msg['lat'], inverse=False)
                # observation.object_info[type][obj_name].x -= 328000
                # observation.object_info[type][obj_name].y -= 3463000

                vxr = msg['vx']
                vyr = msg['vy'] 
                v_obs = abs(ego[3] - math.sqrt(vxr**2 + vyr**2))

                
                # if obj_name == '104':
                #     print('='*10,'104','='*10)
                #     print(f'v_ego = {ego[3]}')
                #     print(f'vx_ref = {vxr}')
                #     print(f'vy_ref = {vyr}')
                #     print(f'obs_v = {v_obs}')

                observation.object_info[type][obj_name].v = v_obs
                observation.object_info[type][obj_name].a = msg['a']
                observation.object_info[type][obj_name].yaw = msg['yaw']
                observation.object_info[type][obj_name].width = msg['width']
                observation.object_info[type][obj_name].length = msg['length'] 
                observation.object_info[type][obj_name].time = msg['time'] 
    
    for id, bmsg in bobs.items():
        obj_name = str(id)
        observation.broken_vehicle[obj_name] = ObjectStatus()
        observation.broken_vehicle[obj_name].v = 0
        observation.broken_vehicle[obj_name].x, observation.broken_vehicle[obj_name].y = lonlat2xy(bmsg['lon'], bmsg['lat'], inverse=False)
        observation.broken_vehicle[obj_name].yaw = bmsg['yaw']
        observation.broken_vehicle[obj_name].width = bmsg['width'] / 100 # cm -> m
        observation.broken_vehicle[obj_name].length = bmsg['length'] / 100
        

    return observation

def start_main():
    first = True
    # print("start")
    # os.environ['ROS_MASTER_URI'] = 'http://tegra-ubuntu:11311'
    demo_planner = IDM()                                                # 以planner为基类的IDM跟驰算法
    ros_msg = RosMsg()                                                  # ros接发msg
    scene_info = DemoSenarioDict()                                      # 场景数据，空字典
    scene_info.dict['task_info']['waypoints'] = ros_msg.trajectory      # 更新途经点(全局轨迹)
    # demo_planner.init(scene_info.dict)                                  # 规控算法初始化，导入地图、起止点、途经点序列等
    obs = Observation()                                                 # 输入进规控算法的背景数据，主车+从车

    last_obs = {}
    new_obs_time = 0

    last_time = time.monotonic()
    while True:
        print('---------------------------- P&C ----------------------------')
        # print(ros_msg.trajectory)
        # print(len(ros_msg.ego))
        if len(ros_msg.ego) != 0:  
            # print(len(ros_msg.trajectory), ' == ? ', len(scene_info.dict['task_info']['waypoints']), '    ', len(demo_planner.all_line))
            # print(ros_msg.trajectory)
            # print(scene_info.dict['task_info']['waypoints'])
            # print(scene_info.dict)

            if len(scene_info.dict) != 0: 

                # print('vehicle',obs.ego_info.x,obs.ego_info.y)
                # print()
                # print(scene_info.dict['task_info']['waypoints'])

                # if demo_planner.xodr_map == 0:
                # # if first == True:
                # #     first = False
                #     scene_info.dict['task_info']['waypoints'] = ros_msg.trajectory
                #     demo_planner.init(scene_info.dict)

                # 任务改变时全局重新规划
                if demo_planner.now_task != ros_msg.trajectory: 
                # if ros_msg.trajectory != []:    
                    demo_planner.init(ros_msg.trajectory)

                # 长时间没有更新背景车时，退回到原始路径
                if last_obs == ros_msg.obs:
                    new_obs_time += 1
                else:
                    new_obs_time = 0
                last_obs = ros_msg.obs
                
                if new_obs_time > 20/target_period:
                    print('=='*10)
                    print('\n\n 20秒没更新障碍物，全局路径退回\n\n')
                    print('=='*10)
                    demo_planner.route = copy.deepcopy(demo_planner.route0)
                    demo_planner.all_local_paths_points = copy.deepcopy(demo_planner.route0)
                    demo_planner.local_paths_points_list = copy.deepcopy(demo_planner.local_paths_points_list0)
                    demo_planner.global_paths_ids_list  = copy.deepcopy(demo_planner.global_paths_ids_list0)
                    demo_planner.num_points_list = copy.deepcopy(demo_planner.num_points_list0)
                    new_obs_time = 0

                print(f'new_obs_time = {new_obs_time*target_period:.2f} s ({new_obs_time*target_period:.0f}/20)')
                # print('ros_msg.obs',ros_msg.obs)

                # print('broken_vehicle : ',ros_msg.broken_vehicle)

                obs = UpdateObs(ros_msg.ego, ros_msg.obs,ros_msg.broken_vehicle)                   # 实时更新每帧背景信息
                action = demo_planner.act(obs,ros_msg.light)                # 运行规控算法，输出规控算法结果：[加速度，前轮转角,转向灯]
                # action = [0.01,0]
                # print(len(scene_info.dict['task_info']['waypoints']))

            else:
                action = [0,0,0]

            print("action = [a, delta, lignt] = ", action)
            ros_msg.PubControl(action)       # 发布，规控算法结果                
        current_time = time.monotonic()
        detal_time = current_time - last_time
        
        if detal_time < target_period:
            print(f"detal_time = {detal_time * 1000:.3f} ms")
            time.sleep(target_period - detal_time)
        else:
            print("\033[1;31mwarning, loop timeout, detal_time = ", detal_time * 1000, '\033[0m')
        last_time = time.monotonic()

if __name__ == '__main__':
    start_main()
