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
        
        # 从配置读取执行参数
        config = config_loader.get_full_config()
        execution_config = config['path_planning']['execution']
        self.velocity_scaling = execution_config['velocity_scaling']
        self.position_tolerance = execution_config['position_tolerance']
        
        # 从配置读取仿真参数
        simulation_config = config['simulation']
        self.timestep = simulation_config['timestep']
    
    def execute_path(self, path: List[List[float]], gripper_action: str = None) -> bool:
        """
        执行路径
        
        Args:
            path: 路径点列表（关节配置）
            gripper_action: 夹爪动作（'open', 'close', None）
            
        Returns:
            True if execution successful
            
        Raises:
            ValueError: 路径无效
            RuntimeError: 执行失败
        """
        if len(path) < 2:
            raise ValueError("Path must have at least 2 points")
        
        # 验证路径点
        for i, config in enumerate(path):
            if not self.arm_controller.validate_joint_configuration(config):
                raise ValueError(f"Invalid joint configuration at point {i}")
        
        # 执行路径
        for i, target_config in enumerate(path):
            # 移动到目标配置
            success = self._move_to_configuration(target_config)
            if not success:
                raise RuntimeError(f"Failed to reach waypoint {i}")
            
            # 在第一个点执行夹爪动作
            if i == 0 and gripper_action == 'close':
                self._close_gripper()
            
            # 在最后一个点执行夹爪动作
            if i == len(path) - 1 and gripper_action == 'open':
                self._open_gripper()
        
        return True
    
    def _move_to_configuration(self, target_config: List[float]) -> bool:
        """
        移动到目标配置
        
        Args:
            target_config: 目标关节配置
            
        Returns:
            True if reached target
        """
        current_config = self.arm_controller.get_current_joint_positions()
        
        # 计算距离
        distance = np.linalg.norm(
            np.array(target_config) - np.array(current_config)
        )
        
        # 如果已经到达，直接返回
        if distance < self.position_tolerance:
            return True
        
        # 计算移动步数（基于速度和时间步）
        move_time = distance / self.velocity_scaling
        num_steps = int(move_time / self.timestep) + 1
        
        # 逐步移动
        for step in range(1, num_steps + 1):
            # 线性插值
            ratio = step / num_steps
            interpolated = (
                np.array(current_config) * (1 - ratio) + 
                np.array(target_config) * ratio
            )
            
            # 设置关节位置
            self.arm_controller.set_joint_positions(interpolated.tolist())
            
            # 等待一个时间步
            time.sleep(self.timestep)
        
        # 设定目标末点，并等待收敛到容差内（超时则失败，暴露问题）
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

        # 超时仍未到达，抛错暴露问题
        final_config = self.arm_controller.get_current_joint_positions()
        final_distance = np.linalg.norm(np.array(target_config) - np.array(final_config))
        raise RuntimeError(f"Failed to reach target, error: {final_distance}")
    
    def _close_gripper(self):
        """关闭夹爪"""
        if hasattr(self.arm_controller, 'close_gripper'):
            self.arm_controller.close_gripper()
    
    def _open_gripper(self):
        """打开夹爪"""
        if hasattr(self.arm_controller, 'open_gripper'):
            self.arm_controller.open_gripper()
    
    def execute_task_sequence(self, point_a: List[float], point_b: List[float], 
                            paths: Dict[str, List[List[float]]]) -> bool:
        """
        执行完整的任务序列：取物 → 穿越 → 放置
        
        Args:
            point_a: A点位置（取物点）
            point_b: B点位置（放置点）
            paths: 包含各阶段路径的字典
                - 'to_a': 到A点的路径
                - 'through_hole': 穿越洞口的路径
                - 'to_b': 到B点的路径
                
        Returns:
            True if task completed successfully
            
        Raises:
            RuntimeError: 任务执行失败
        """
        # 阶段1: 移动到A点
        if 'to_a' not in paths:
            raise ValueError("Missing path to point A")
        
        success = self.execute_path(paths['to_a'])
        if not success:
            raise RuntimeError("Failed to reach point A")
        
        # 阶段2: 抓取物体
        self._close_gripper()
        time.sleep(self.timestep * 10)  # 等待夹爪关闭
        
        # 阶段3: 穿越洞口到B点
        if 'through_hole' in paths:
            success = self.execute_path(paths['through_hole'])
        elif 'to_b' in paths:
            success = self.execute_path(paths['to_b'])
        else:
            raise ValueError("Missing path to point B")
        
        if not success:
            raise RuntimeError("Failed to reach point B")
        
        # 阶段4: 释放物体
        self._open_gripper()
        time.sleep(self.timestep * 10)  # 等待夹爪打开
        
        return True
