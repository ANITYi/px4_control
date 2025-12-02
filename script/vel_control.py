#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import threading
import sys, select, termios, tty
import time
import math # 新增：用于弧度转角度
from mavros_msgs.msg import PositionTarget, State
from geometry_msgs.msg import PoseStamped, TwistStamped
# 新增：用于将四元数转换为欧拉角
from tf.transformations import euler_from_quaternion

# --- 键盘映射配置 (美国手) ---
KEY_MAPPINGS = {
    'w': [ 0.0,  0.0,  1.0,  0.0],  # 上升
    's': [ 0.0,  0.0, -1.0,  0.0],  # 下降
    'a': [ 0.0,  0.0,  0.0,  1.0],  # 左旋转
    'd': [ 0.0,  0.0,  0.0, -1.0],  # 右旋转
    'i': [ 1.0,  0.0,  0.0,  0.0],  # 前进
    'k': [-1.0,  0.0,  0.0,  0.0],  # 后退
    'j': [ 0.0,  1.0,  0.0,  0.0],  # 向左平移
    'l': [ 0.0, -1.0,  0.0,  0.0],  # 向右平移
}

# --- 全局变量 ---
target_vel = [0.0, 0.0, 0.0, 0.0] # [vx, vy, vz, yaw_rate]
current_state = State()

# 遥测数据
current_pos = [0.0, 0.0, 0.0] # x, y, z
current_real_vel = [0.0, 0.0, 0.0] # vx, vy, vz
current_yaw_deg = 0.0 # 新增：当前航向角(度)

exit_flag = False
key_timeout = 0.1 

# --- 回调函数 ---
def state_cb(msg):
    global current_state
    current_state = msg

# 修改：位置回调中增加姿态解算
def pos_cb(msg):
    global current_pos, current_yaw_deg
    # 1. 更新位置
    current_pos = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
    
    # 2. 更新航向角 (四元数 -> 欧拉角)
    orientation_q = msg.pose.orientation
    orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
    
    # euler_from_quaternion 返回 (roll, pitch, yaw)
    (roll, pitch, yaw) = euler_from_quaternion(orientation_list)
    
    # 将弧度转换为度数，方便阅读
    current_yaw_deg = math.degrees(yaw)

def vel_cb(msg):
    global current_real_vel
    current_real_vel = [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z]

# --- 键盘读取函数 ---
def getKey():
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], key_timeout)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

# --- 发送指令的线程 ---
def publisher_thread():
    global target_vel, exit_flag
    
    raw_pub = rospy.Publisher('mavros/setpoint_raw/local', PositionTarget, queue_size=10)
    rate = rospy.Rate(20) 

    while not rospy.is_shutdown() and not exit_flag:
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = PositionTarget.FRAME_BODY_NED
        msg.type_mask = 1479 

        msg.velocity.x = target_vel[0]
        msg.velocity.y = target_vel[1]
        msg.velocity.z = target_vel[2]
        msg.yaw_rate   = target_vel[3]

        raw_pub.publish(msg)
        rate.sleep()

# --- 主程序 ---
if __name__=="__main__":
    settings = termios.tcgetattr(sys.stdin)
    rospy.init_node('px4_body_vel_monitor_yaw')
    
    rospy.Subscriber("mavros/state", State, state_cb)
    rospy.Subscriber("mavros/local_position/pose", PoseStamped, pos_cb)
    rospy.Subscriber("mavros/local_position/velocity_local", TwistStamped, vel_cb)

    pub_t = threading.Thread(target=publisher_thread)
    pub_t.start()

    print("""
    ---------------------------
    PX4 键盘控制 (带航向显示)
    ---------------------------
    i / k : 前进 / 后退
    j / l : 向左 / 向右
    w / s : 上升 / 下降
    a / d : 左转 / 右转
    
    松开按键 -> 自动悬停
    CTRL-C  -> 退出
    ---------------------------
    等待飞控连接...
    """)

    while not current_state.connected:
        time.sleep(0.1)
    
    print("飞控已连接！")

    try:
        while not rospy.is_shutdown():
            key = getKey()
            
            if key in KEY_MAPPINGS:
                target_vel = KEY_MAPPINGS[key]
            elif key == '\x03': 
                exit_flag = True
                break
            else:
                target_vel = [0.0, 0.0, 0.0, 0.0]

            # 修改：在显示字符串中增加 Yaw
            # 格式说明：
            #  Pos: 显示位置 X Y Z
            #  Yaw: 显示航向角 (度)
            #  Vel: 显示速度 X
            status_str = (
                f"\r"
                f"Pos[m]: [X {current_pos[0]:5.2f}, Y {current_pos[1]:5.2f}, Z {current_pos[2]:5.2f}] | "
                f"Yaw[°]: {current_yaw_deg:6.1f} | "
                f"Vel[m/s]: [X {current_real_vel[0]:5.2f}, Y {current_real_vel[1]:5.2f}, Z {current_real_vel[2]:5.2f}]"
                f"\033[K" 
            )
            sys.stdout.write(status_str)
            sys.stdout.flush()

    except Exception as e:
        print(f"\nError: {e}")

    finally:
        sys.stdout.write("\n")
        exit_flag = True
        pub_t.join()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)