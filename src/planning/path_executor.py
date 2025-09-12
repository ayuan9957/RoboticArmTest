#!/usr/bin/env python3
"""
Path Executor Module

路径执行模块，执行规划好的路径。
MVP版本：只实现最基本的路径执行功能。

配置驱动：所有参数从config.json读取
错误处理：失败立即抛出异常，无后备方案
"""

import numpy as np
from typing import List, Dict, Any
import time
import pybullet as p


class PathExecutor:
    """路径执行器"""
    
    def __init__(self, arm_controller, config_loader):
        """
        初始化路径执行器
        
        Args:
            arm_controller: 机械臂控制器
            config_loader: 配置加载器
        """
        self.arm_controller = arm_controller
        self.config_loader = config_loader
        
        # 
        config = config_loader.get_full_config()
        execution_config = config['path_planning']['execution']
        self.velocity_scaling = execution_config['velocity_scaling']
        self.position_tolerance = execution_config['position_tolerance']
        
        # 
        simulation_config = config['simulation']
        self.timestep = simulation_config['timestep']
    
    def execute_path(self, path: List[List[float]], gripper_action: str = None) -> bool:
       
        if len(path) < 2:
            raise ValueError("Path must have at least 2 points")
        
        # 
        for i, config in enumerate(path):
            if not self.arm_controller.validate_joint_configuration(config):
                raise ValueError(f"Invalid joint configuration at point {i}")
        
        
        for i, target_config in enumerate(path):
           
            success = self._move_to_configuration(target_config)
            if not success:
                raise RuntimeError(f"Failed to reach waypoint {i}")
            
            
            if i == 0 and gripper_action == 'close':
                self._close_gripper()
            
            # 
            if i == len(path) - 1 and gripper_action == 'open':
                self._open_gripper()
        
        return True
    
    def _move_to_configuration(self, target_config: List[float]) -> bool:
        
        current_config = self.arm_controller.get_current_joint_positions()
        
  
        distance = np.linalg.norm(
            np.array(target_config) - np.array(current_config)
        )
        
       
        if distance < self.position_tolerance:
            return True
        
       
        move_time = distance / self.velocity_scaling
        num_steps = int(move_time / self.timestep) + 1
        
        # 
        for step in range(1, num_steps + 1):
           
            ratio = step / num_steps
            interpolated = (
                np.array(current_config) * (1 - ratio) + 
                np.array(target_config) * ratio
            )
            
            
            self.arm_controller.set_joint_positions(interpolated.tolist())
            
          
            time.sleep(self.timestep)
        
      
        self.arm_controller.set_joint_positions(target_config)

        wait_start = time.time()
        max_wait = max(self.timestep, move_time)
        while time.time() - wait_start < max_wait:
            final_config = self.arm_controller.get_current_joint_positions()
            final_distance = np.linalg.norm(
                np.array(target_config) - np.array(final_config)
            )
            if final_distance <= self.position_tolerance:
                return True
            time.sleep(self.timestep)

        #        final_config = self.arm_controller.get_current_joint_positions()
        final_distance = np.linalg.norm(np.array(target_config) - np.array(final_config))
        raise RuntimeError(f"Failed to reach target, error: {final_distance}")
    
    def _close_gripper(self):
        
        if hasattr(self.arm_controller, 'close_gripper'):
            self.arm_controller.close_gripper()
    
    def _open_gripper(self):
        
        if hasattr(self.arm_controller, 'open_gripper'):
            self.arm_controller.open_gripper()
    
    def execute_task_sequence(self, point_a: List[float], point_b: List[float], 
                            paths: Dict[str, List[List[float]]]) -> bool:
        
        if 'to_a' not in paths:
            raise ValueError("Missing path to point A")
        
        success = self.execute_path(paths['to_a'])
        if not success:
            raise RuntimeError("Failed to reach point A")
        
        
        self._close_gripper()
        time.sleep(self.timestep * 10)  
        
       
        if 'through_hole' in paths:
            success = self.execute_path(paths['through_hole'])
        elif 'to_b' in paths:
            success = self.execute_path(paths['to_b'])
        else:
            raise ValueError("Missing path to point B")
        
        if not success:
            raise RuntimeError("Failed to reach point B")
        
        
        self._open_gripper()
        time.sleep(self.timestep * 10)  # 等待夹爪打开
        
        return True

    def _move_to_configuration_reset(self, target_config: List[float]) -> bool:
        
        current_config = self.arm_controller.get_current_joint_positions()

        distance = np.linalg.norm(np.array(target_config) - np.array(current_config))
        if distance < self.position_tolerance:
            return True

        move_time = distance / self.velocity_scaling
        num_steps = int(move_time / self.timestep) + 1
        num_steps = max(2, num_steps)

        robot_id = self.arm_controller.robot_loader.get_robot_id()
        joint_indices = self.arm_controller.robot_loader.joint_indices
        cid = self.arm_controller.physics_client

        for step in range(1, num_steps + 1):
            ratio = step / num_steps
            interpolated = (
                np.array(current_config) * (1 - ratio) + np.array(target_config) * ratio
            ).tolist()
            # 将KDL顺序转换为PyBullet顺序
            q_pb = self.arm_controller._to_pb_order(interpolated)
            for j, jid in enumerate(joint_indices):
                p.resetJointState(robot_id, jid, float(q_pb[j]), physicsClientId=cid)
            time.sleep(self.timestep)

        final_config = self.arm_controller.get_current_joint_positions()
        final_distance = np.linalg.norm(np.array(target_config) - np.array(final_config))
        if final_distance > self.position_tolerance:
            raise RuntimeError(f"Failed to reach target, error: {final_distance}")
        return True
