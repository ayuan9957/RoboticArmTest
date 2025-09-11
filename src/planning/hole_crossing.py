#!/usr/bin/env python3
"""
Hole Crossing Strategy Module

洞口穿越策略模块，提供专门的洞口穿越路径规划策略。
包括偏向采样、关键路径点生成、分阶段规划等功能。

配置驱动设计，所有参数从config.json读取。
"""

import numpy as np
from typing import List, Tuple, Dict, Any, Optional
import random


class HoleCrossingStrategy:
    """洞口穿越策略"""
    
    def __init__(self, arm_controller, environment, config_loader):
        """
        初始化洞口穿越策略
        
        Args:
            arm_controller: 机械臂控制器
            environment: 环境管理器
            config_loader: 配置加载器
        """
        self.arm_controller = arm_controller
        self.environment = environment
        self.config_loader = config_loader
        
        # 从配置读取参数
        config = config_loader.get_full_config()
        self.hole_bias_rate = config['path_planning']['ai_rrt_star']['hole_bias_rate']
        
        # 获取洞口信息
        self.hole_info = self.environment.get_hole_info()
        self.wall_info = self.environment.get_wall_info()
        
        # 获取机械臂自由度
        self.dof = self.arm_controller.kinematics_engine.get_num_joints()
    
    def compute_passage_waypoints(self) -> List[Tuple[List[float], Optional[List[float]]]]:
        """
        计算穿越洞口的关键路径点（笛卡尔空间）
        
        Returns:
            关键路径点列表：[(位置, 姿态), ...]
        """
        hole_center = self.hole_info['center']
        hole_dims = self.hole_info['dimensions']
        wall_thickness = self.wall_info['dimensions']['thickness']
        
        # 根据洞口尺寸自动计算接近距离（洞口宽度的1/6，确保安全）
        approach_distance = min(hole_dims['width'], hole_dims['height']) / 6.0
        
        # 计算关键路径点
        waypoints = []
        
        # 入口点：洞口前方
        entry_point = [
            hole_center[0] - wall_thickness/2 - approach_distance,
            hole_center[1],
            hole_center[2]
        ]
        waypoints.append((entry_point, None))
        
        # 洞口中心点
        center_point = hole_center.copy()
        waypoints.append((center_point, None))
        
        # 出口点：洞口后方
        exit_point = [
            hole_center[0] + wall_thickness/2 + approach_distance,
            hole_center[1],
            hole_center[2]
        ]
        waypoints.append((exit_point, None))
        
        return waypoints
    
    def biased_sampling_cartesian(self) -> List[float]:
        """
        在笛卡尔空间进行偏向洞口的采样
        
        Returns:
            笛卡尔空间采样点
        """
        hole_center = self.hole_info['center']
        hole_dims = self.hole_info['dimensions']
        wall_thickness = self.wall_info['dimensions']['thickness']
        
        # 在洞口附近采样
        # 添加随机扰动，但保持在洞口范围内
        sampled_pos = [
            hole_center[0] + random.uniform(-hole_dims['width']/4, hole_dims['width']/4),
            hole_center[1] + random.uniform(-wall_thickness/2, wall_thickness/2),  # Y方向在墙厚度范围内
            hole_center[2] + random.uniform(-hole_dims['height']/4, hole_dims['height']/4)
        ]
        
        return sampled_pos
    
    def biased_sampling_joint(self, current_config: List[float]) -> List[float]:
        """
        关节空间偏向采样
        
        Args:
            current_config: 当前关节配置
            
        Returns:
            采样的关节配置
        """
        if random.random() < self.hole_bias_rate:
            # 偏向洞口采样
            cartesian_sample = self.biased_sampling_cartesian()
            
            # 尝试求解逆运动学
            joint_sample = self.arm_controller.inverse_kinematics(
                cartesian_sample, 
                seed_angles=current_config
            )
            
            if joint_sample is not None:
                return joint_sample
        
        # 随机采样
        joint_limits = self.arm_controller.kinematics_engine.get_joint_limits()
        joint_sample = []
        for lower, upper in joint_limits:
            joint_sample.append(random.uniform(lower, upper))
        
        return joint_sample
    
    def validate_hole_crossing(self, path: List[List[float]]) -> bool:
        """
        验证路径是否成功穿越洞口
        
        Args:
            path: 路径点列表（关节空间）
            
        Returns:
            True if path successfully crosses the hole
        """
        if len(path) < 2:
            return False
        
        hole_center = self.hole_info['center']
        wall_pos = self.wall_info['position']
        wall_thickness = self.wall_info['dimensions']['thickness']
        
        # 检查起点和终点是否在墙的两侧
        start_pos, _ = self.arm_controller.forward_kinematics(path[0])
        end_pos, _ = self.arm_controller.forward_kinematics(path[-1])
        
        # 墙的X范围
        wall_x_min = wall_pos[0] - wall_thickness/2
        wall_x_max = wall_pos[0] + wall_thickness/2
        
        # 检查是否穿越
        if start_pos[0] < wall_x_min and end_pos[0] > wall_x_max:
            # 从前向后穿越
            return self._check_path_through_hole(path)
        elif start_pos[0] > wall_x_max and end_pos[0] < wall_x_min:
            # 从后向前穿越
            return self._check_path_through_hole(path)
        
        return False
    
    def _check_path_through_hole(self, path: List[List[float]]) -> bool:
        """
        检查路径是否通过洞口
        
        Args:
            path: 路径点列表
            
        Returns:
            True if path goes through hole
        """
        hole_center = self.hole_info['center']
        hole_dims = self.hole_info['dimensions']
        
        # 洞口边界
        hole_y_min = hole_center[1] - hole_dims['width']/2
        hole_y_max = hole_center[1] + hole_dims['width']/2
        hole_z_min = hole_center[2] - hole_dims['height']/2
        hole_z_max = hole_center[2] + hole_dims['height']/2
        
        # 检查路径上是否有点在洞口内
        for config in path:
            pos, _ = self.arm_controller.forward_kinematics(config)
            
            # 检查是否在洞口Y-Z平面内
            if (hole_y_min <= pos[1] <= hole_y_max and 
                hole_z_min <= pos[2] <= hole_z_max):
                return True
        
        return False
    
    def compute_hole_approach_config(self, from_front: bool = True) -> Optional[List[float]]:
        """
        计算接近洞口的关节配置
        
        Args:
            from_front: True表示从前方接近，False表示从后方
            
        Returns:
            接近洞口的关节配置，失败返回None
        """
        hole_center = self.hole_info['center']
        hole_dims = self.hole_info['dimensions']
        wall_thickness = self.wall_info['dimensions']['thickness']
        
        # 根据洞口尺寸计算接近距离
        approach_distance = min(hole_dims['width'], hole_dims['height']) / 4.0
        
        # 计算接近点
        if from_front:
            approach_pos = [
                hole_center[0] - wall_thickness/2 - approach_distance,
                hole_center[1],
                hole_center[2]
            ]
        else:
            approach_pos = [
                hole_center[0] + wall_thickness/2 + approach_distance,
                hole_center[1],
                hole_center[2]
            ]
        
        # 获取当前配置作为种子
        current_config = self.arm_controller.get_current_joint_positions()
        
        # 求解逆运动学
        approach_config = self.arm_controller.inverse_kinematics(
            approach_pos,
            seed_angles=current_config
        )
        
        return approach_config
    
    def get_hole_constraints(self) -> Dict[str, Any]:
        """
        获取洞口约束条件
        
        Returns:
            包含洞口尺寸、位置等约束的字典
        """
        return {
            'hole_center': self.hole_info['center'],
            'hole_dimensions': self.hole_info['dimensions'],
            'wall_position': self.wall_info['position'],
            'wall_dimensions': self.wall_info['dimensions'],
            'bias_rate': self.hole_bias_rate
        }
    
    def is_config_near_hole(self, joint_config: List[float], threshold: float = None) -> bool:
        """
        检查配置是否接近洞口
        
        Args:
            joint_config: 关节配置
            threshold: 距离阈值，None则根据洞口尺寸自动计算
            
        Returns:
            True if configuration is near hole
        """
        pos, _ = self.arm_controller.forward_kinematics(joint_config)
        hole_center = self.hole_info['center']
        hole_dims = self.hole_info['dimensions']
        
        # 如果没有指定阈值，根据洞口尺寸自动计算（洞口对角线长度的一半）
        if threshold is None:
            threshold = np.sqrt(hole_dims['width']**2 + hole_dims['height']**2) / 2.0
        
        distance = np.linalg.norm(np.array(pos) - np.array(hole_center))
        return distance < threshold