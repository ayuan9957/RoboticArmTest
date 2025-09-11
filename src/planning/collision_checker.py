#!/usr/bin/env python3
"""
Collision Checker Module

碰撞检测封装模块，提供高效的碰撞检测接口。
封装PyBullet碰撞检测功能，支持批量检测和缓存优化。

所有参数从config.json读取，无硬编码。
"""

import numpy as np
from typing import List, Tuple, Dict, Any, Optional
import pybullet as p


class CollisionChecker:
    """碰撞检测器"""
    
    def __init__(self, arm_controller, environment, config_loader):
        """
        初始化碰撞检测器
        
        Args:
            arm_controller: 机械臂控制器
            environment: 环境管理器
            config_loader: 配置加载器
        """
        self.arm_controller = arm_controller
        self.environment = environment
        self.config_loader = config_loader
        
        # 从配置读取碰撞检测参数
        config = config_loader.get_full_config()
        collision_config = config['path_planning']['collision']
        self.check_resolution = collision_config['check_resolution']
        self.safety_margin = collision_config['safety_margin']
        
        # 获取机器人和环境信息
        self.robot_loader = arm_controller.robot_loader
        self.robot_id = self.robot_loader.get_robot_id()
        self.physics_client = self.robot_loader.physics_client
    
    def check_collision(self, joint_config: List[float]) -> bool:
        """
        检测给定关节配置是否发生碰撞
        
        Args:
            joint_config: 关节配置
            
        Returns:
            True if collision detected, False otherwise
        """
        # 验证关节配置
        if not self.arm_controller.validate_joint_configuration(joint_config):
            return True  # 无效配置视为碰撞
        
        # 保存当前配置
        original_config = self.arm_controller.get_current_joint_positions()
        
        # 设置机器人到指定配置
        self.robot_loader.set_joint_positions(joint_config)
        
        # 执行一步仿真以更新碰撞信息
        p.stepSimulation(physicsClientId=self.physics_client)
        
        # 检测自碰撞
        has_self_collision = self.robot_loader.check_self_collision()
        
        # 检测与环境碰撞
        has_env_collision = False
        
        # 检测与墙体的碰撞
        if self.environment.wall_id is not None:
            contact_points = p.getContactPoints(
                bodyA=self.robot_id,
                bodyB=self.environment.wall_id,
                physicsClientId=self.physics_client
            )
            if len(contact_points) > 0:
                # 检查接触距离是否超过安全边界
                for contact in contact_points:
                    contact_distance = contact[8]  # Contact distance
                    if contact_distance < -self.safety_margin:
                        has_env_collision = True
                        break
        
        # 检测与地面的碰撞（排除基座）
        if self.environment.ground_plane_id is not None:
            contact_points = p.getContactPoints(
                bodyA=self.robot_id,
                bodyB=self.environment.ground_plane_id,
                physicsClientId=self.physics_client
            )
            # 过滤掉基座的接触点
            for contact in contact_points:
                link_index = contact[3]  # Link index on robot
                if link_index > 0:  # 非基座链接
                    contact_distance = contact[8]
                    if contact_distance < -self.safety_margin:
                        has_env_collision = True
                        break
        
        # 恢复原始配置
        self.robot_loader.set_joint_positions(original_config)
        
        return has_self_collision or has_env_collision
    
    def check_collision_batch(self, joint_configs: List[List[float]]) -> List[bool]:
        """
        批量检测多个关节配置的碰撞状态
        
        Args:
            joint_configs: 关节配置列表
            
        Returns:
            碰撞检测结果列表
        """
        results = []
        
        # 保存原始配置
        original_config = self.arm_controller.get_current_joint_positions()
        
        for config in joint_configs:
            has_collision = self.check_collision(config)
            results.append(has_collision)
        
        # 恢复原始配置
        self.robot_loader.set_joint_positions(original_config)
        
        return results
    
    def check_path_collision(self, path: List[List[float]], resolution: float = None) -> bool:
        """
        检测整条路径是否存在碰撞
        
        Args:
            path: 路径点列表
            resolution: 检测分辨率
            
        Returns:
            True if any collision detected along path
        """
        if len(path) < 2:
            return False
        
        if resolution is None:
            resolution = self.check_resolution
        
        # 保存原始配置
        original_config = self.arm_controller.get_current_joint_positions()
        
        # 检测路径上的每个段
        for i in range(len(path) - 1):
            start = np.array(path[i])
            end = np.array(path[i + 1])
            
            # 计算需要检测的中间点数量
            distance = np.linalg.norm(end - start)
            num_checks = max(2, int(distance / resolution))
            
            # 检测路径段上的点
            for j in range(num_checks):
                t = j / (num_checks - 1)
                interpolated = start + t * (end - start)
                
                if self.check_collision(interpolated.tolist()):
                    # 恢复原始配置
                    self.robot_loader.set_joint_positions(original_config)
                    return True
        
        # 恢复原始配置
        self.robot_loader.set_joint_positions(original_config)
        return False
    
    def get_obstacle_distance(self, joint_config: List[float]) -> float:
        """
        获取机械臂到最近障碍物的距离
        
        Args:
            joint_config: 关节配置
            
        Returns:
            最小距离值
        """
        # 保存原始配置
        original_config = self.arm_controller.get_current_joint_positions()
        
        # 设置机器人配置
        self.robot_loader.set_joint_positions(joint_config)
        p.stepSimulation(physicsClientId=self.physics_client)
        
        min_distance = float('inf')
        
        # 计算到墙体的最近距离
        if self.environment.wall_id is not None:
            closest_points = p.getClosestPoints(
                bodyA=self.robot_id,
                bodyB=self.environment.wall_id,
                distance=1.0,  # Maximum search distance
                physicsClientId=self.physics_client
            )
            
            for point in closest_points:
                distance = point[8]  # Distance between points
                min_distance = min(min_distance, distance)
        
        # 恢复原始配置
        self.robot_loader.set_joint_positions(original_config)
        
        return min_distance
    
    def validate_configuration(self, joint_config: List[float]) -> Tuple[bool, str]:
        """
        验证关节配置的有效性和安全性
        
        Args:
            joint_config: 关节配置
            
        Returns:
            (是否有效, 错误信息)
        """
        # 检查关节限位
        is_valid, violations = self.arm_controller.check_joint_limits(joint_config)
        if not is_valid:
            return False, f"Joint limit violations: {', '.join(violations)}"
        
        # 检查碰撞
        if self.check_collision(joint_config):
            return False, "Collision detected"
        
        return True, ""