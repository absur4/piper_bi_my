#!/usr/bin/env python

import rospy
import time
import random
from moveit_ctrl.srv import JointMoveitCtrl, JointMoveitCtrlRequest
from tf.transformations import quaternion_from_euler

def call_joint_moveit_ctrl_arm(joint_states, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_arm")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_arm", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = joint_states
        request.gripper = 0.0
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_arm")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_arm, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def call_joint_moveit_ctrl_gripper(gripper_position, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_gripper")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_gripper", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = [0.0] * 6
        request.gripper = gripper_position
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_gripper")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_gripper, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def call_joint_moveit_ctrl_piper(joint_states, gripper_position, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_piper")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_piper", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        request.joint_states = joint_states
        request.gripper = gripper_position
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_piper")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_piper, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

def convert_endpose(endpose):
    if len(endpose) == 6:
        x, y, z, roll, pitch, yaw = endpose
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
        return [x, y, z, qx, qy, qz, qw]

    elif len(endpose) == 7:
        return endpose  # 直接返回四元数

    else:
        raise ValueError("Invalid endpose format! Must be 6 (Euler) or 7 (Quaternion) values.")

def call_joint_moveit_ctrl_endpose(endpose, max_velocity=0.5, max_acceleration=0.5):
    rospy.wait_for_service("joint_moveit_ctrl_endpose")
    try:
        moveit_service = rospy.ServiceProxy("joint_moveit_ctrl_endpose", JointMoveitCtrl)
        request = JointMoveitCtrlRequest()
        
        request.joint_states = [0.0] * 6  # 填充6个关节状态
        request.gripper = 0.0
        request.max_velocity = max_velocity
        request.max_acceleration = max_acceleration
        request.joint_endpose = convert_endpose(endpose)  # 自动转换

        response = moveit_service(request)
        if response.status:
            rospy.loginfo("Successfully executed joint_moveit_ctrl_endpose")
        else:
            rospy.logwarn(f"Failed to execute joint_moveit_ctrl_endpose, error code: {response.error_code}")
    except rospy.ServiceException as e:
        rospy.logerr(f"Service call failed: {str(e)}")

# 此处关节限制仅为测试使用，实际关节限制以READEME中为准
def randomval():
    arm_position = [
        random.uniform(-0.2, 0.2),  # 关节1
        random.uniform(0, 0.5),  # 关节2
        random.uniform(-0.5, 0),  # 关节3
        random.uniform(-0.2, 0.2),  # 关节4
        random.uniform(-0.2, 0.2),  # 关节5
        random.uniform(-0.2, 0.2)   # 关节6
    ]
    gripper_position = random.uniform(0, 0.035)

    return arm_position, gripper_position

def main():
    rospy.init_node("piper_rotate_and_grasp", anonymous=True)
    
    # 90度右转对应的弧度（-1.57 rad）
    left_90_joint = [1.57, 0.2, -0.2, 0.0, 0.0, 0.0]
    
    # 坐标转换：当底座向右转 90 度后
    # 原本的正前方 (X) 现在变成了全局坐标系的右方 (-Y)
    # 原本的左方 (Y) 现在变成了全局坐标系的前方 (X)
    # 为了简化，我们直接在旋转后的局部坐标系下考虑：
    # 抓取点在此时“前方” 0.3m，即相对于底座在 Y=-0.3, X=0 的位置（全局）
    # 但 MoveIt 的 endpose 通常基于 base_link。
    
    # 定义旋转后的目标位姿（基于 base_link 坐标系）
    # 注意：Yaw 也要旋转 -1.57 才能保持夹爪相对于物体方向正确
    pre_grasp_pose = [0.0, 0.450, 0.100, 0.0, 1.57, 1.57] 
    grasp_pose     = [0.0, 0.50, 0.05, 0.0, 1.57, 1.57]
    lift_pose      = [0.0, 0.30, 0.25, 0.0, 1.57, 1.57]
    
    rospy.loginfo("开始执行：右转 90 度并抓取...")

    # 步骤 0: 整体向右旋转 90 度
    rospy.loginfo("步骤 0: 向右旋转 90 度")
    call_joint_moveit_ctrl_arm(left_90_joint, max_velocity=0.3)
    time.sleep(1)

    # 步骤 1: 张开夹爪
    rospy.loginfo("步骤 1: 张开夹爪")
    call_joint_moveit_ctrl_gripper(0.065)
    time.sleep(1)

    # 步骤 2: 移动到旋转后的预备点
    rospy.loginfo("步骤 2: 移动到预备点")
    call_joint_moveit_ctrl_endpose(pre_grasp_pose, max_velocity=0.3)
    time.sleep(1)

    # 步骤 3: 伸手抓取 (在旋转后的方向上前进)
    rospy.loginfo("步骤 3: 靠近物体")
    call_joint_moveit_ctrl_endpose(grasp_pose, max_velocity=0.2)
    time.sleep(1)

    # 步骤 4: 闭合夹爪
    rospy.loginfo("步骤 4: 闭合夹爪")
    call_joint_moveit_ctrl_gripper(0.01)
    time.sleep(1)

    # 步骤 5: 抬起物体
    rospy.loginfo("步骤 5: 抬起物体")
    call_joint_moveit_ctrl_endpose(lift_pose, max_velocity=0.2)

    rospy.loginfo("任务完成！")


if __name__ == "__main__":
    main()
