import math
import rospy
from common_msgs.msg import sensorgps
from common_msgs.msg import controlcmd   
from common_msgs.msg import sensorobjects  
from device_msgs.msg import participantTrajectories
from common_msgs.msg import trafficlightlist
from common_msgs.msg import staticobjects
import time
import numpy as np
# from common_msgs.msg import Header
# from perception_msgs.msg import RoadMarkers

class RosMsg():
    def __init__(self):
        self.ego = [0, 0, 0, 0, 0, 0, 2, 5, 0, 0]  # 主车，[frame_number, lon, lat, v, a, yaw, width, length, utmx, utmy]
        self.obs = {}                # 从车, {type : {id : {lon, lat, v, a, yaw, width, length}}}
        self.trajectory = []        # 全局路经，[[lon, lat, angle(deg,east-0/north-90), speed_limit(km/h), status(0start/1finishi/2normal/3necessary)], []]
        self.last_ego = []          # 上一帧主车信息
        self.light = {}             # 红绿灯 {id:[color,lon,lat]}
        self.marker = []            # 路标信息，[[id, xabs, yabs, type(type ：1-直行  2-直行左转 3-直行右转 4-直行左转右转 5-左转 6-右转)],[]]
        self.broken_vehicle = {}      # 故障车 {id : {lon, lat, yaw, width, length}}
        self.work_zone = {}           # 施工区 {id : [points]}
        rospy.init_node("msg_node", anonymous=True)
        rospy.Subscriber("sensorgps", sensorgps, self.UpdateEgo)
        rospy.Subscriber("/objectTrack/track_results8CornerForRviz", sensorobjects, self.UpdateObs)
        rospy.Subscriber("test_trajectory_req", participantTrajectories, self.UpdateTrajectory)
        rospy.Subscriber("tftrafficlight", trafficlightlist, self.UpdateLight)
        rospy.Subscriber("staticobject", staticobjects, self.UpdateStatic)

        self.pub = rospy.Publisher("controlcmd", controlcmd, queue_size=1)


    def UpdateEgo(self, data):
        """更新主车数据"""
        # print('ego data')
        self.last_ego = self.ego
        self.ego = [data.timestamp, data.lon, data.lat,
                    data.velocity,
                    math.sqrt(data.accx ** 2 + data.accy ** 2), 
                    data.heading, data.speedN,data.speedE]
        # print(self.ego)

    def UpdateObs(self, data):
        """更新从车数据"""
        # print('obs data')
        # print('data :',data)

        self.obs = {'vehicle': {}, 'bicycle': {}, 'pedestrian': {},'bus': {}, 'tricycle': {}, 
                    'cone': {}, 'truck': {}, 'ambulance':{}, 'others': {}}
        # time match
        # now_time = time.time()# * 1000
        # if np.abs(now_time - data.header.time_stamp) > 2:
        #     print('obs time stamp not match')
        # else:
        for one_obs in data.obs:
            temp_type = ''
            if one_obs.classification == 0:     
                temp_type = 'vehicle'
            elif one_obs.classification == 1:                        
                temp_type = 'bicycle'
            elif one_obs.classification == 2:                         
                temp_type = 'bus'
            elif one_obs.classification == 3:                        
                temp_type = 'tricycle'
            elif one_obs.classification == 4:                       
                temp_type = 'pedestrian'
            elif one_obs.classification == 5:                        
                temp_type = 'cone' 
            elif one_obs.classification == 6:                       
                temp_type = 'truck'
            elif one_obs.classification == 9:                       
                temp_type = 'ambulance'
            else:                                           
                temp_type = 'others'
            if temp_type in self.obs.keys():
                self.obs[temp_type].update({str(one_obs.id) : {}})
                self.obs[temp_type][str(one_obs.id)].update({'lon' : one_obs.longtitude})
                self.obs[temp_type][str(one_obs.id)].update({'lat': one_obs.latitude})
                self.obs[temp_type][str(one_obs.id)].update({'v': math.sqrt(one_obs. relspeedy **2 + one_obs.relspeedx**2)})
                self.obs[temp_type][str(one_obs.id)].update({'vx': one_obs.relspeedx})
                self.obs[temp_type][str(one_obs.id)].update({'vy': one_obs.relspeedy})
                self.obs[temp_type][str(one_obs.id)].update({'a': 0})
                self.obs[temp_type][str(one_obs.id)].update({'yaw': one_obs.azimuth})
                self.obs[temp_type][str(one_obs.id)].update({'width': one_obs.width})
                self.obs[temp_type][str(one_obs.id)].update({'length': one_obs.length})
                self.obs[temp_type][str(one_obs.id)].update({'time': data.timestamp})
        # print(self.obs['bicycle'])
        

    def UpdateTrajectory(self, data):
        """更新全局轨迹数据"""
        self.trajectory = []
        for one_pont in data.value:
            self.trajectory.append([one_pont.longitude, one_pont.latitude, one_pont.courseAngle, one_pont.speed, one_pont.siteType])

    def PubControl(self, action):
        """发布控制结果"""
        result = controlcmd()

        result.acceleration = action[0] # 加速度
        result.wheel_angle = action[1] # 前轮转角
        result.gear = 4 # 挡位
        result.turnlight = action[2] # 转向灯语

        self.pub.publish(result)

    def UpdateLight(self, data):
        """更新红绿灯"""
        self.light = {}
        for TrafficLight in data.SingleTrafficLight:
            self.light[TrafficLight.id] = [TrafficLight.color, TrafficLight.lon, TrafficLight.lat]

    def UpdateStatic(self, data):
        "更新故障车和施工区"
        self.broken_vehicle = {}
        self.work_zone = {}

        for one_obs in data.obs:
            if one_obs.classification == 0:
                # 施工区
                self.work_zone[str(one_obs.id)] = one_obs.points

            elif one_obs.classification == 1:
                # 故障车
                self.broken_vehicle[str(one_obs.id)]={
                    'lon':one_obs.longtitude,
                    'lat':one_obs.latitude,
                    'yaw':one_obs.heading,
                    'width':one_obs.width,
                    'length':one_obs.length
                    }

        print('static123')



    # def UpdateMarker(self, data):
    #     """更新标志"""
    #     for i in data.roadmarker:
    #         temp_marker = [i.id, i.xabs, i.yabs, i.type]
    #         self.marker.append(temp_marker)


