#!/usr/bin/env python3

import math
import threading

import rospy
import tf.transformations as tft
from gazebo_msgs.msg import ModelState, ModelStates
from geometry_msgs.msg import Twist


class CmdVelModelState:
    def __init__(self):
        self.model_name = rospy.get_param("~model_name", rospy.get_namespace().strip("/"))
        self.reference_frame = rospy.get_param("~reference_frame", "world")
        self.rate = rospy.get_param("~rate", 100.0)
        self.timeout = rospy.get_param("~cmd_timeout", 0.5)

        self.lock = threading.Lock()
        self.pose = None
        self.linear_x = 0.0
        self.angular_z = 0.0
        self.last_cmd_time = rospy.Time(0)
        self.last_update_time = rospy.Time.now()

        self.pub_model_state = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.model_states_callback, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.cmd_vel_callback, queue_size=1)

        rospy.Timer(rospy.Duration(1.0 / self.rate), self.timer_callback)
        rospy.loginfo("cmd_vel_model_state started: model=%s topic=%scmd_vel", self.model_name, rospy.get_namespace())

    def model_states_callback(self, msg):
        try:
            index = msg.name.index(self.model_name)
        except ValueError:
            return

        with self.lock:
            if self.pose is None:
                self.pose = msg.pose[index]

    def cmd_vel_callback(self, msg):
        with self.lock:
            self.linear_x = msg.linear.x
            self.angular_z = msg.angular.z
            self.last_cmd_time = rospy.Time.now()

    def timer_callback(self, _event):
        now = rospy.Time.now()
        with self.lock:
            if self.pose is None:
                self.last_update_time = now
                return

            dt = (now - self.last_update_time).to_sec()
            self.last_update_time = now
            if dt <= 0.0 or dt > 0.2:
                return

            linear_x = self.linear_x
            angular_z = self.angular_z
            if (now - self.last_cmd_time).to_sec() > self.timeout:
                linear_x = 0.0
                angular_z = 0.0

            quat = (
                self.pose.orientation.x,
                self.pose.orientation.y,
                self.pose.orientation.z,
                self.pose.orientation.w,
            )
            roll, pitch, yaw = tft.euler_from_quaternion(quat)

            yaw += angular_z * dt
            self.pose.position.x += linear_x * math.cos(yaw) * dt
            self.pose.position.y += linear_x * math.sin(yaw) * dt
            next_quat = tft.quaternion_from_euler(roll, pitch, yaw)
            self.pose.orientation.x = next_quat[0]
            self.pose.orientation.y = next_quat[1]
            self.pose.orientation.z = next_quat[2]
            self.pose.orientation.w = next_quat[3]

            model_state = ModelState()
            model_state.model_name = self.model_name
            model_state.pose = self.pose
            model_state.twist.linear.x = linear_x
            model_state.twist.angular.z = angular_z
            model_state.reference_frame = self.reference_frame

        self.pub_model_state.publish(model_state)


if __name__ == "__main__":
    rospy.init_node("cmd_vel_model_state")
    CmdVelModelState()
    rospy.spin()
