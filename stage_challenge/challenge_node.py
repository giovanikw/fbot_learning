#!/usr/bin/env python3

import rclpy
import math
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, Pose

class ChallengeNode(Node):
    def __init__(self):
        super().__init__('challenge_node')
        self.odom_sub = self.create_subscription(Odometry,'/odom', self.odomCallback,10)
        self.laser_sub = self.create_subscription(LaserScan, '/base_scan', self.laserCallback, 10)

        self.walk_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.execute)
        
        self.laser_data = ""
        
    
    def odomCallback(self, msg: Odometry):
        '''
        Callback function for odometry data.
        This function is called every time a new odometry message is received.
        From it, you can get the position and orientation of the robot.
        '''
        robotPos_x = msg.pose.pose.position.x
        robotPos_y = msg.pose.pose.position.y
        
        (_, _, self.yaw) = self.euler_from_quaternion(msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w)

        self.robotPosLive = robotPos_x, robotPos_y
    
    def euler_from_quaternion(self,x, y, z, w):

        t0 = +2.0 * (w * x + y * z)
        t1 = +1.0 - 2.0 * (x * x + y * y)
        roll_x = math.atan2(t0, t1)
    
        t2 = +2.0 * (w * y - z * x)
        t2 = +1.0 if t2 > +1.0 else t2
        t2 = -1.0 if t2 < -1.0 else t2
        pitch_y = math.asin(t2)
    
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        yaw_z = math.atan2(t3, t4)
    
        return roll_x, pitch_y, yaw_z # in radians       



    def laserCallback(self, msg: LaserScan):
        '''
        Callback function for laser scan data.
        This function is called every time a new laser scan message is received.
        From it, you can get the laser scan data.1 fo
        '''

        self.laser_data = msg.ranges



    def execute(self):
        '''
        This function is called periodically by the timer.
        It is responsible for controlling the robot's movement.
        It should publish a Twist message to the /cmd_vel topic to control the robot.
        ''' 
        # Here you can implement your control logic
        msg = Twist()
        ob_laser = self.laser_data
        
        goalPos = (5,4)
        robotPos = ((self.robotPosLive[0] - 7.04 ), (self.robotPosLive[1] -7.04))
        
        theta = math.atan2(goalPos[0] - robotPos[0], goalPos[1] - robotPos[1])
        distancia = math.dist((robotPos[0], robotPos[1]), goalPos)

        if(distancia<5):
            vel_x = 0.0
        else:
            vel_x = 1.0


        print(vel_x)

        ang_zGoal = 1.0*(theta - self.yaw) # Corrige o angulo do robo direcionando para o objetivo 
        ang_z = 0.30

        #lógica de obstáculos
        dist_direita = ob_laser[0:90] #Array do scan na direita
        dist_centro = ob_laser[90:180]  #Array do scan no centro
        dist_esquerda = ob_laser[180:270] #Array do scan na esquerda


        obs_dir = any(num <= 0.50 for num in dist_direita)
        obs_cent = any(num <= 0.50 for num in dist_centro)
        obs_esq = any(num <= 0.50 for num in dist_esquerda)

        if(not obs_cent):    
            msg.linear.x = vel_x
            msg.angular.z = ang_zGoal
            self.walk_pub.publish(msg)    
        
        elif (obs_cent):
            if(obs_dir):
                msg.angular.z= 0.20
                self.walk_pub.publish(msg)

            elif(obs_esq):
                msg.angular.z= -0.20
                self.walk_pub.publish(msg)
            else:
                msg.angular.z = 3.14
        
        elif(obs_dir):
            msg.angular.z = -0.20
            self.walk_pub.publish(msg)
        elif(obs_esq):
            msg.angular.z = 0.20
            self.walk_pub.publish(msg)
        


def main(args=None):
    rclpy.init(args=args)
    node = ChallengeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
