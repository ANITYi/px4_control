# px4无人机几种不同的控制方法


## 1 位置控制
```shell
python3 pose_control.py
```
## 2 速度控制
```shell
python3 vel_control.py
```

## 3 混合控制
在PX4个MAVROS的开发中，利用OFFBOARD模式下`SET_POSITION_TARGET_LOCAL_NED`消息的灵活性，**同时控制不同层级的物理量**（如同时控制位置和速度、或同时控制速度和加速度），或者在**不同轴上使用不同的控制方式**

控制方式的核心在于`type_mask`（类型掩码的位操作）

### 3.1 混合控制掩码定义

MAVROS中，主要使用`mavros_msgs/PositionTarget`消息来发送控制指令，这个消息包含了一个`type_mask`字段

每一位（Bit）代表忽略某个控制量，**如果把某一位设为1，飞控就会忽略该数值，设置为0，飞控则会执行该数值**
|位（Bit）|值（Decimal，十进制）|（含义（设置为1即忽略）|对应变量|
|:-------|:-------|:-------|:-------|
|0|1|忽略 位置X|`position.x`|
|1|2|忽略 位置Y|`position.y`|
|2|4|忽略 位置Z|`position.z`|
|3|8|忽略 速度X|`velocity.x`|
|4|16|忽略 速度Y|`velocity.y`|
|5|32|忽略 速度Z|`velocity.z`|
|6|64|忽略 加速度X|`acceleration_or_force.z`|
|7|128|忽略 加速度Y|`acceleration_or_force.y`|
|8|256|忽略 加速度Z|`acceleration_or_force.z`|
|9|512|保留/力控制|-|
|10|1024|忽略 偏航角|`yaw`|
|11|2048|忽略偏航速率|`yaw_rate`|

### 3.2 常见的混合控制模式
#### A 位置保持 + 速度前馈
即告诉无人机去某个位置，并以什么样的速度过去

**掩码计算**
- 启用 位置（XYZ） + 速度（XYZ）+ Yaw
- 忽略 加速度（64 + 128 + 256） + YawRate（2048）
- type_mask = 64 + 128 + 256 + 2048 = 2496

#### B XY速度控制 + Z轴高度控制（vel XY + Pos Z)
希望无人机在某一个高度上飞行
**掩码计算**
- 启用 位置Z + 速度XY + Yaw
- 忽略 位置XY（1 + 2） 速度Z（32） 加速度XYZ（64 + 128 + 256）偏航速率（2048）
- type_mask = 1 + 2 + 32 + 64 + 128 +256 + 2048 

#### C 速度控制 + 偏航角控制（Vel XYZ + Yaw）
**掩码计算**
- 启用 速度XYZ + 偏航角Yaw
- 忽略 位置XYZ（1 + 2 + 4） 加速度（64 + 128 + 256） + 偏航速率（2048）
- type_mask = 1 + 2 + 4 + 64 + 128 + 256 + 2048

### 3.3 定义一个消息
```python
from mavros_msgs.msg import PositionTarget
import rospy

msg = msg = PositionTarget()
msg.header.stamp = rospy.Time.now()

"""
这里选择消息的坐标系，一共有四种
uint8 FRAME_LOCAL_NED=1 # 无人机解锁位置时 固定的点 （绝对坐标系）
uint8 FRAME_LOCAL_OFFSET_NED=7 # 无人机当前位置 （相对坐标系）x的方向始终向北
uint8 FRAME_BODY_NED=8 # 无人机自身位置实时为原点
uint8 FRAME_BODY_OFFSET_NED=9 # 相对于上一时刻计算出的一个固定的世界坐标系
"""
msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
# 比如用位置控制 + 速度前馈控制
type_mask = 64 + 128 + 256 + 2048 = 2496
msg.type_mask = type_mask
# 设置位置
msg.position.x = 1
msg.position.y = 1
msg.position.z = 2

# 设置速度
msg.velocity.x = 0.5
msg.velocity.y = 0.5
msg.velocity.z = 0.5

# 设置偏航角 弧度制
msg.yaw = 0

"""
没有用到的消息，加速度和偏航速率和力控制
msg.acceleration_or_force.x = ax 
msg.acceleration_or_force.y = ay 
msg.acceleration_or_force.z = az

msg.yaw_rate = yaw_rate
"""

```

