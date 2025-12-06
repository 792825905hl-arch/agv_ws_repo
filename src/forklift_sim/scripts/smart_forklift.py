#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
import ros_numpy  
import numpy as np
from sensor_msgs.msg import PointCloud2 
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker
import time

class PIDController:
    def __init__(self, kp, ki, kd, max_out):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_out = max_out
        self.prev_error = 0
        self.integral = 0

    def update(self, target, current):
        error = target - current
        self.integral += error
        derivative = error - self.prev_error
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        self.prev_error = error
        return max(min(output, self.max_out), -self.max_out)

class SmartForklift:
    def __init__(self):
        rospy.init_node('smart_forklift_node')
        
        self.sub_lidar = rospy.Subscriber('/livox/lidar_converted', PointCloud2, self.lidar_callback)
        self.pub_cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=1)
        self.pub_marker = rospy.Publisher('/detect_marker', Marker, queue_size=1)
        
        self.STATE_SEARCH = 0  
        self.STATE_WAIT   = 99 
        self.STATE_ALIGN  = 1  
        self.STATE_GO     = 2  
        self.STATE_STOP   = 3  
        self.state = self.STATE_SEARCH
        
        self.wait_start_time = 0
        
        # 参数
        self.target_dist = 1.3        
        self.roi_x_min = 0.5           
        self.roi_x_max = 8.0           
        self.roi_y_width = 2.0  # 收窄一点，既然现在坐标准了
        self.roi_z_bottom = -2.5       
        self.roi_z_top = -0.5         
        self.box_points_threshold = 10 
        
        self.missed_count = 0
        self.max_missed_tolerance = 15 
        
        # PID (慢速版)
        self.pid_turn = PIDController(0.4, 0.0, 0.5, max_out=0.3)
        self.pid_speed = PIDController(0.4, 0.0, 0.05, max_out=0.3)

        rospy.loginfo(">>> 智能叉车 (标准坐标+转向修正版) 启动！")

    def lidar_callback(self, msg):
        try:
            pc = ros_numpy.numpify(msg)
        except Exception as e:
            return

        points = np.zeros((pc.shape[0], 3))
        
        # 【修正 1】还原标准坐标读取 (因为地面是红色的，说明X是正前方)
        points[:,0] = pc['x']
        points[:,1] = pc['y']
        points[:,2] = pc['z']

        # ROI 过滤
        mask = (points[:, 0] > self.roi_x_min) & (points[:, 0] < self.roi_x_max) & \
               (np.abs(points[:, 1]) < self.roi_y_width) & \
               (points[:, 2] > self.roi_z_bottom) & (points[:, 2] < self.roi_z_top)
        valid_points = points[mask]

        # 目标提取
        target_x, target_y = 0.0, 0.0
        current_frame_has_target = False

        if len(valid_points) > self.box_points_threshold:
            current_frame_has_target = True
            target_x = np.mean(valid_points[:, 0])
            target_y = np.mean(valid_points[:, 1])
            self.publish_marker(target_x, target_y)
            self.missed_count = 0 
        else:
            self.publish_marker(0, 0, delete=True)
            self.missed_count += 1

        is_target_valid = (self.missed_count < self.max_missed_tolerance)
        cmd = Twist()

        # --- 状态机 ---

        if self.state == self.STATE_SEARCH:
            if current_frame_has_target:
                rospy.loginfo(">>> [1/4] 发现目标！停车冷静...")
                cmd.angular.z = 0.0
                self.pub_cmd.publish(cmd)
                self.wait_start_time = rospy.Time.now().to_sec()
                self.state = self.STATE_WAIT
            else:
                cmd.angular.z = 0.2 # 慢速搜寻
        
        elif self.state == self.STATE_WAIT:
            cmd.angular.z = 0.0
            cmd.linear.x = 0.0
            if rospy.Time.now().to_sec() - self.wait_start_time > 1.5:
                if is_target_valid:
                    rospy.loginfo(">>> [2/4] 冷静结束，开始对准")
                    self.state = self.STATE_ALIGN
                else:
                    self.state = self.STATE_SEARCH

        elif self.state == self.STATE_ALIGN:
            if not is_target_valid:
                self.state = self.STATE_SEARCH 
            else:
                if current_frame_has_target:
                    turn = self.pid_turn.update(0, target_y)
                    
                    # 【修正 2】反转转向方向！
                    cmd.angular.z = -turn 
                    
                    rospy.loginfo_throttle(0.5, f"对准中... 偏差: {target_y:.2f}m")
                    if abs(target_y) < 0.15:
                        rospy.loginfo(f">>> [3/4] 对准完毕，出发！")
                        self.state = self.STATE_GO
                else:
                    cmd.angular.z = 0.0

        elif self.state == self.STATE_GO:
            if not is_target_valid:
                cmd.linear.x = 0.0
                self.state = self.STATE_SEARCH
            else:
                if current_frame_has_target:
                    turn = self.pid_turn.update(0, target_y)
                    # 【修正 2】反转转向方向！
                    cmd.angular.z = -turn 

                    speed = self.pid_speed.update(self.target_dist, target_x)
                    cmd.linear.x = abs(speed) 

                    rospy.loginfo_throttle(0.5, f"前进... 距离: {target_x:.2f}m")
                    if target_x <= self.target_dist:
                        self.state = self.STATE_STOP
                else:
                    cmd.linear.x = 0.1
                    cmd.angular.z = 0.0

        elif self.state == self.STATE_STOP:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            rospy.loginfo_throttle(2, ">>> [4/4] 任务完成 <<<")
            if current_frame_has_target and target_x > self.target_dist + 0.5:
                self.state = self.STATE_GO

        self.pub_cmd.publish(cmd)

    def publish_marker(self, x, y, delete=False):
        marker = Marker()
        marker.header.frame_id = "livox_avia"
        marker.header.stamp = rospy.Time.now()
        marker.type = Marker.CUBE
        marker.action = Marker.DELETE if delete else Marker.ADD
        marker.id = 0
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = -1.5 
        marker.scale.x = 0.5
        marker.scale.y = 1.0
        marker.scale.z = 1.0
        marker.color.a = 0.8
        marker.color.g = 1.0
        self.pub_marker.publish(marker)

if __name__ == '__main__':
    try:
        SmartForklift()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
