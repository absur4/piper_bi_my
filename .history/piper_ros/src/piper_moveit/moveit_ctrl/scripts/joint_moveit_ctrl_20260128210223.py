def main():
    rospy.init_node("piper_rotate_and_grasp_with_home", anonymous=True)
    
    # 定义初始位置 (全 0 弧度)
    home_joint = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    
    # 90度左转对应的弧度
    left_90_joint = [1.57, 0.2, -0.2, 0.0, 0.0, 0.0]
    
    # 定义位姿 (注意：夹爪限位建议在 0.035 以内以防报错)
    pre_grasp_pose = [0.0, 0.450, 0.100, 0.0, 1.57, 1.57] 
    grasp_pose     = [0.0, 0.50, 0.05, 0.0, 1.57, 1.57]
    lift_pose      = [0.0, 0.30, 0.25, 0.0, 1.57, 1.57]
    
    rospy.loginfo("开始执行任务...")

    # 步骤 0: 旋转到位
    call_joint_moveit_ctrl_arm(left_90_joint, max_velocity=0.3)
    time.sleep(1)

    # 步骤 1: 张开夹爪 (注意：软件限位最大通常为 0.035)
    rospy.loginfo("步骤 1: 张开夹爪")
    call_joint_moveit_ctrl_gripper(0.035) 
    time.sleep(1)

    # ... 步骤 2-5: 执行抓取和抬起 (逻辑同你之前的脚本) ...
    rospy.loginfo("步骤 2-5: 正在抓取...")
    call_joint_moveit_ctrl_endpose(pre_grasp_pose, max_velocity=0.3)
    time.sleep(1)
    call_joint_moveit_ctrl_endpose(grasp_pose, max_velocity=0.2)
    time.sleep(1)
    call_joint_moveit_ctrl_gripper(0.01) # 闭合夹爪
    time.sleep(1)
    call_joint_moveit_ctrl_endpose(lift_pose, max_velocity=0.2)
    time.sleep(1)

    # ==========================================
    # 新增步骤 6: 释放物体并返回初始状态
    # ==========================================
    rospy.loginfo("步骤 6: 释放物体并返回初始状态")
    
    # 1. 再次张开夹爪释放物体
    call_joint_moveit_ctrl_gripper(0.035)
    time.sleep(1)
    
    # 2. 调用关节控制回到全 0 位置
    call_joint_moveit_ctrl_arm(home_joint, max_velocity=0.3)
    
    rospy.loginfo("任务完成，机械臂已归位！")