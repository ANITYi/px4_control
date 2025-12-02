#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import threading
import time
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State

# --- 全局变量 ---
# 默认目标位置：起飞后悬停在 (0, 0, 2)
current_target = [0.0, 0.0, 2.0] 
current_state = State()
exit_flag = False

# --- 回调函数 ---
def state_cb(msg):
    global current_state
    current_state = msg

# --- 发送指令的子线程 ---
def publisher_thread():
    global current_target, exit_flag
    
    # 初始化发布者
    local_pos_pub = rospy.Publisher("mavros/setpoint_position/local", PoseStamped, queue_size=10)
    rate = rospy.Rate(20) # 20Hz 发送频率

    pose = PoseStamped()

    while not rospy.is_shutdown() and not exit_flag:
        # 填充数据
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = current_target[0]
        pose.pose.position.y = current_target[1]
        pose.pose.position.z = current_target[2]
        
        # 这里固定朝向为正东 (Yaw=0)，如果需要改变朝向需计算四元数
        pose.pose.orientation.w = 1.0 
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0

        local_pos_pub.publish(pose)
        rate.sleep()


# --- 主程序 ---
def main():
    global current_target, exit_flag
    
    rospy.init_node('px4_goto_controller', anonymous=True)
    
    # 订阅状态
    rospy.Subscriber("mavros/state", State, state_cb)

    # 1. 启动发布线程 (关键：必须先启动这个，保证心跳)
    pub_t = threading.Thread(target=publisher_thread)
    pub_t.start()

    print("\n-----------------------------------------")
    print(" PX4 位置指令发送器 (Coordinate Commander)")
    print("-----------------------------------------")
    print("等待飞控连接...")
    
    # 等待连接
    while not rospy.is_shutdown() and not current_state.connected:
        time.sleep(0.1)
    
    print("飞控已连接！")
    print("正在尝试自动解锁并起飞至默认高度 (0, 0, 2)...")
    
    print("\n可以开始输入坐标了。")
    print("格式: x y z (空格分隔，单位米)")
    print("例如: 5 0 10 (向东飞5米，高度10米)")
    print("输入 'q' 退出脚本")
    print("-----------------------------------------\n")

    # 2. 主循环：处理键盘输入
    while not rospy.is_shutdown():
        try:
            # input() 是阻塞的，程序会停在这里等待你按回车
            # 但因为有 pub_t 线程在后台跑，所以飞机不会掉下来
            user_input = input("请输入目标坐标 (x y z) >> ")
            
            if user_input.lower() == 'q':
                print("退出程序...")
                break
            
            # 解析字符串
            parts = user_input.split()
            if len(parts) != 3:
                print("错误：请输入3个数字，用空格分开！")
                continue
            
            x = float(parts[0])
            y = float(parts[1])
            z = float(parts[2])

            # 安全检查：防止输入负高度导致撞地
            if z < 0:
                print("警告：高度不能为负数！已自动修正为 0.5m")
                z = 0.5

            # 更新全局目标，子线程会自动读取新值
            current_target = [x, y, z]
            print(f"--> 指令已发送: 飞向 [{x}, {y}, {z}]")

        except ValueError:
            print("错误：输入包含非数字字符！")
        except Exception as e:
            print(f"发生错误: {e}")
            break

    # 退出清理
    exit_flag = True
    pub_t.join()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass