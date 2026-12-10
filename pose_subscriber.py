#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose   # 位置话题消息接口

class TurtleController(Node):   # 定义TurtleController类，继承自Node
    def __init__(self):
        super().__init__("turtle_controller")   # 调用父类构造函数设置节点名称
        # 创建话题发布者cmd_pub_ 
        self.cmd_pub_ = self.create_publisher(
            Twist, "/turtle1/cmd_vel", 10)
        # 创建话题订阅者 pose_sub_
        # create_subscription 有四个入口参数：消息接口类型、话题名称、
        # 回调函数（后台收到数据时就调用它进行处理）、历史队列长度 10
        self.pose_sub_ = self.create_subscription(
            Pose, "/turtle1/pose", self.on_pose_received_, 10)
        self.target_x_ = 1.0    # 目标位置 x，默认值 1.0
        self.target_y_ = 1.0    # 目标位置 y，默认值 1.0
        self.k_ = 1.0           # 比例系数，控制输出 = 误差 × 比例系数
        self.max_speed_ = 3.0   # 最大线速度，默认值 3.0

    def on_pose_received_(self, pose):   
        msg = Twist()
        # 1. 记录当前位置
        current_x = pose.x    
        current_y = pose.y
        self.get_logger().info(f"当前位置:(x={current_x:f},y={current_y:f})")
        # 2. 计算与目标之间的距离，以及与当前海龟朝向的角度差（欧氏距离公式）
        distance = math.sqrt(
            (self.target_x_ - current_x) ** 2 +
            (self.target_y_ - current_y) ** 2)
        angle = math.atan2(self.target_y_ - current_y,
                           self.target_x_ - current_x) - pose.theta
        # 3. 核心的闭环控制策略
        if distance > 0.1:          # 若距离 > 0.1，继续运动
            if math.fabs(angle) > 0.2:   # 若角度差 > 0.2，则原地旋转
                msg.angular.z = angle
            else:                   # 通过比例控制器计算输出速度
                msg.linear.x = self.k_ * distance   # 线速度 = 比例系数 × 距离
        # 4. 限制最大值并发布消息
        if msg.linear.x > self.max_speed_:   # 限制线速度最大值
            msg.linear.x = self.max_speed_
        self.cmd_pub_ .publish(msg)

def main(args = None):
    rclpy.init(args = args)
    node = TurtleController()
    rclpy.spin(node)
    rclpy.shutdown()