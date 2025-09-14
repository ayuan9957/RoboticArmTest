#!/usr/bin/env python3
"""
AI-Enhanced RRT* Path Planner

AI增强的RRT*路径规划器，通过智能采样、自适应参数和启发式引导
提升路径规划效率和成功率，特别优化洞口穿越场景。

错误处理：失败立即抛出异常，无后备方案
"""

import numpy as np
from typing import List, Tuple, Optional, Dict, Any
from scipy.spatial import KDTree
import random
import math
from .collision_checker import CollisionChecker
from .hole_crossing import HoleCrossingStrategy

# RRT*算法参数
ENABLED = True
MAX_ITERATIONS = 5000
STEP_SIZE = 0.1
GOAL_SAMPLE_RATE = 0.15
SEARCH_RADIUS = 0.5
HOLE_BIAS_RATE = 0.3
ENFORCE_HOLE_CROSSING = False
GOAL_TOLERANCE = 0.01  # 目标到达精度容差（弧度）
CACHE_SIZE_RATIO = 50  # 缓存大小比例（最大迭代次数除以此值）


class TreeNode:
    """RRT*树节点"""
    def __init__(self, config: List[float], parent: Optional['TreeNode'] = None):
        self.config = np.array(config)
        self.parent = parent
        self.cost = 0.0 if parent is None else parent.cost + np.linalg.norm(self.config - parent.config)
        self.children = []
    
    def add_child(self, child: 'TreeNode'):
        """添加子节点"""
        self.children.append(child)
        child.parent = self
    
    def remove_child(self, child: 'TreeNode'):
        """移除子节点"""
        if child in self.children:
            self.children.remove(child)


class AdaptiveParameters:
    """自适应参数管理器"""
    def __init__(self):
        self.step_size = STEP_SIZE
        self.goal_sample_rate = GOAL_SAMPLE_RATE
        self.search_radius = SEARCH_RADIUS
        self.iteration_count = 0
        self.success_count = 0
        self.failure_count = 0
        # 自适应调整参数（基于初始值的比例）
        self.adjustment_interval = 100
        self.low_success_threshold = 0.3
        self.high_success_threshold = 0.7
        self.step_decrease_factor = 0.9
        self.step_increase_factor = 1.1
        self.goal_rate_increase_factor = 1.1
        self.goal_rate_decrease_factor = 0.9
        self.max_goal_rate = self.goal_sample_rate * 2  # 最大为初始值的2倍
        self.min_goal_rate = self.goal_sample_rate / 2  # 最小为初始值的一半
    
    def update(self, success: bool):
        """根据成功率更新参数"""
        self.iteration_count += 1
        if success:
            self.success_count += 1
        else:
            self.failure_count += 1
        
        # 按间隔调整参数
        if self.iteration_count % self.adjustment_interval == 0:
            success_rate = self.success_count / max(1, self.success_count + self.failure_count)
            
            # 成功率低时减小步长，增加目标偏向
            if success_rate < self.low_success_threshold:
                self.step_size *= self.step_decrease_factor
                self.goal_sample_rate = min(self.max_goal_rate, self.goal_sample_rate * self.goal_rate_increase_factor)
            # 成功率高时增大步长，减少目标偏向
            elif success_rate > self.high_success_threshold:
                self.step_size *= self.step_increase_factor
                self.goal_sample_rate = max(self.min_goal_rate, self.goal_sample_rate * self.goal_rate_decrease_factor)
            
            # 重置计数
            self.success_count = 0
            self.failure_count = 0


class AIRRTStarPlanner:
    """AI增强的RRT*路径规划器"""
    
    def __init__(self, arm_controller, environment, config_loader, collision_checker=None):
        """
        初始化AI RRT*规划器
        
        Args:
            arm_controller: 机械臂控制器实例
            environment: 环境管理实例
            config_loader: 配置加载器
            collision_checker: 碰撞检测器实例（可选，如果不提供则创建新的）
        """
        self.arm_controller = arm_controller
        self.environment = environment
        self.config_loader = config_loader
        
        # 初始化参数（使用文件内常量）
        self.max_iterations = MAX_ITERATIONS
        self.params = AdaptiveParameters()
        # 是否强制穿洞（默认否）
        self.enforce_hole = ENFORCE_HOLE_CROSSING
        
        # 初始化组件
        if collision_checker is None:
            self.collision_checker = CollisionChecker(arm_controller, environment, config_loader)
        else:
            self.collision_checker = collision_checker
        self.hole_strategy = HoleCrossingStrategy(arm_controller, environment, config_loader)
        
        # 获取关节限位
        self.joint_limits = arm_controller.get_joint_limits()
        self.dof = len(self.joint_limits)
        
        # 经验缓存（用于智能采样）
        self.success_configs = []  # 成功路径上的配置
        self.max_cache_size = self.max_iterations // CACHE_SIZE_RATIO  # 缓存大小为最大迭代次数的2%
    
    def plan(self, start_config: List[float], goal_config: List[float]) -> List[List[float]]:
        """
        执行AI增强的路径规划
        
        Args:
            start_config: 起始关节配置
            goal_config: 目标关节配置
            
        Returns:
            路径点列表，每个点是关节配置
            
        Raises:
            ValueError: 配置无效
            RuntimeError: 规划失败
        """
        # 验证输入
        if not self.arm_controller.validate_joint_configuration(start_config):
            raise ValueError(f"Invalid start configuration: {start_config}")
        
        if not self.arm_controller.validate_joint_configuration(goal_config):
            raise ValueError(f"Invalid goal configuration: {goal_config}")
        
        # 检查起止点是否有碰撞
        if self.collision_checker.check_collision(start_config):
            raise ValueError("Start configuration has collision")
        
        if self.collision_checker.check_collision(goal_config):
            raise ValueError("Goal configuration has collision")
        
        # 初始化树
        root = TreeNode(start_config)
        tree_nodes = [root]
        
        # 构建KD树用于快速最近邻搜索
        configs = np.array([root.config])
        
        # 主循环
        for iteration in range(self.max_iterations):
            # 智能采样
            sample_config = self._intelligent_sampling(goal_config)
            
            # 找最近节点
            kdtree = KDTree(configs)
            dist, idx = kdtree.query(sample_config)
            nearest_node = tree_nodes[idx]
            
            # 扩展新节点
            new_config = self._steer(nearest_node.config, sample_config, self.params.step_size)
            
            # 碰撞检测
            if not self.collision_checker.check_collision(new_config):
                # 找邻近节点
                near_indices = kdtree.query_ball_point(new_config, self.params.search_radius)
                near_nodes = [tree_nodes[i] for i in near_indices]
                
                # 选择最佳父节点
                best_parent = self._choose_best_parent(near_nodes, new_config)
                
                # 创建新节点
                new_node = TreeNode(new_config, best_parent)
                best_parent.add_child(new_node)
                tree_nodes.append(new_node)
                
                # 更新配置数组
                configs = np.vstack([configs, new_config])
                
                # 重连线优化
                self._rewire(near_nodes, new_node)
                
                # 更新自适应参数
                self.params.update(success=True)
                
                # 检查是否到达目标（使用严格的精度要求）
                if np.linalg.norm(new_config - np.array(goal_config)) < GOAL_TOLERANCE:
                    # 找到路径，提取并返回
                    path = self._extract_path(new_node)

                    # 确保路径以精确的目标配置结束
                    if not np.allclose(path[-1], goal_config, atol=1e-6):
                        path.append(goal_config.tolist() if isinstance(goal_config, np.ndarray) else goal_config)

                    # 缓存成功配置
                    self._cache_success_configs(path)

                    return path
            else:
                self.params.update(success=False)
        
        # 规划失败
        raise RuntimeError(f"Failed to find path after {self.max_iterations} iterations")
    
    def plan_through_hole(self, start_config: List[float], goal_config: List[float]) -> List[List[float]]:
        """
        规划穿越洞口的路径
        
        Args:
            start_config: 起始关节配置
            goal_config: 目标关节配置
            
        Returns:
            穿越洞口的路径点列表
            
        Raises:
            RuntimeError: 规划失败
        """
        # 计算洞口接近配置
        approach_config = self.hole_strategy.compute_hole_approach_config(from_front=True)
        
        if approach_config is None:
            raise RuntimeError("Cannot compute hole approach configuration")
        
        # 分阶段规划
        # 阶段1: 起点到洞口入口
        try:
            path1 = self.plan(start_config, approach_config)
        except RuntimeError as e:
            raise RuntimeError(f"Failed to plan path to hole entrance: {e}")
        
        # 阶段2: 穿越洞口
        exit_config = self.hole_strategy.compute_hole_approach_config(from_front=False)
        if exit_config is None:
            raise RuntimeError("Cannot compute hole exit configuration")
        
        try:
            path2 = self._plan_with_hole_bias(approach_config, exit_config)
        except RuntimeError as e:
            raise RuntimeError(f"Failed to plan path through hole: {e}")
        
        # 阶段3: 洞口出口到目标
        try:
            path3 = self.plan(exit_config, goal_config)
        except RuntimeError as e:
            raise RuntimeError(f"Failed to plan path from hole to goal: {e}")
        
        # 合并路径（去除重复点）
        full_path = path1[:-1] + path2[:-1] + path3
        
        # 验证路径穿越洞口
        if not self.hole_strategy.validate_hole_crossing(full_path):
            raise RuntimeError("Path does not properly cross through hole")
        
        return full_path
    
    def _intelligent_sampling(self, goal_config: List[float]) -> np.ndarray:
        """AI增强的智能采样"""
        rand = random.random()
        
        # 采样策略比例（基于配置的偏向率）
        experience_rate = self.hole_strategy.hole_bias_rate  # 使用配置的洞口偏向率作为经验采样率
        goal_rate = self.params.goal_sample_rate
        hole_rate = self.hole_strategy.hole_bias_rate
        
        # 归一化概率
        total_rate = experience_rate + goal_rate + hole_rate
        experience_threshold = experience_rate / total_rate
        goal_threshold = (experience_rate + goal_rate) / total_rate
        hole_threshold = (experience_rate + goal_rate + hole_rate) / total_rate
        
        # 从成功经验中采样
        if rand < experience_threshold and self.success_configs:
            base_config = random.choice(self.success_configs)
            # 添加小扰动（扰动幅度为步长的1/4）
            noise = np.random.normal(0, self.params.step_size/4, self.dof)
            sample = base_config + noise
            # 确保在限位内
            return self._clip_to_limits(sample)
        
        # 目标偏向采样
        elif rand < goal_threshold:
            return np.array(goal_config)
        
        # 洞口偏向采样
        elif rand < hole_threshold:
            return self.hole_strategy.biased_sampling_joint(goal_config)
        
        # 完全随机采样
        else:
            return self._random_sample()
    
    def _random_sample(self) -> np.ndarray:
        """随机采样"""
        sample = []
        for lower, upper in self.joint_limits:
            sample.append(random.uniform(lower, upper))
        return np.array(sample)
    
    def _steer(self, from_config: np.ndarray, to_config: np.ndarray, step_size: float) -> np.ndarray:
        """从from_config向to_config扩展step_size距离"""
        direction = to_config - from_config
        distance = np.linalg.norm(direction)
        
        if distance <= step_size:
            return to_config
        
        return from_config + direction * (step_size / distance)
    
    def _choose_best_parent(self, near_nodes: List[TreeNode], new_config: np.ndarray) -> TreeNode:
        """选择最佳父节点（考虑代价）"""
        best_parent = near_nodes[0]
        best_cost = best_parent.cost + np.linalg.norm(new_config - best_parent.config)
        
        for node in near_nodes[1:]:
            cost = node.cost + np.linalg.norm(new_config - node.config)
            if cost < best_cost:
                # 检查连接是否无碰撞
                if not self._check_edge_collision(node.config, new_config):
                    best_cost = cost
                    best_parent = node
        
        return best_parent
    
    def _rewire(self, near_nodes: List[TreeNode], new_node: TreeNode):
        """重连线优化"""
        for node in near_nodes:
            if node == new_node.parent:
                continue
            
            new_cost = new_node.cost + np.linalg.norm(node.config - new_node.config)
            
            if new_cost < node.cost:
                # 检查连接是否无碰撞
                if not self._check_edge_collision(new_node.config, node.config):
                    # 更新父节点
                    if node.parent:
                        node.parent.remove_child(node)
                    new_node.add_child(node)
                    node.cost = new_cost
                    
                    # 递归更新子节点代价
                    self._update_children_cost(node)
    
    def _update_children_cost(self, node: TreeNode):
        """递归更新子节点代价"""
        for child in node.children:
            child.cost = node.cost + np.linalg.norm(child.config - node.config)
            self._update_children_cost(child)
    
    def _check_edge_collision(self, config1: np.ndarray, config2: np.ndarray) -> bool:
        """检查两个配置之间的边是否有碰撞"""
        distance = np.linalg.norm(config2 - config1)
        num_checks = max(2, int(distance / (self.params.step_size / 2)))
        
        for i in range(1, num_checks):
            t = i / num_checks
            interpolated = config1 + t * (config2 - config1)
            if self.collision_checker.check_collision(interpolated.tolist()):
                return True
        
        return False
    
    def _extract_path(self, goal_node: TreeNode) -> List[List[float]]:
        """从目标节点提取路径"""
        path = []
        current = goal_node
        
        while current is not None:
            path.append(current.config.tolist())
            current = current.parent
        
        path.reverse()
        return path
    
    def _cache_success_configs(self, path: List[List[float]]):
        """缓存成功路径上的配置"""
        # 随机选择路径上的一些点加入缓存（选择路径长度的1/5，最多10个）
        num_samples = min(max(1, len(path) // 5), min(10, len(path)))
        indices = random.sample(range(len(path)), num_samples)
        
        for idx in indices:
            self.success_configs.append(np.array(path[idx]))
        
        # 限制缓存大小
        if len(self.success_configs) > self.max_cache_size:
            self.success_configs = self.success_configs[-self.max_cache_size:]
    
    def _clip_to_limits(self, config: np.ndarray) -> np.ndarray:
        """将配置裁剪到关节限位内"""
        clipped = config.copy()
        for i, (lower, upper) in enumerate(self.joint_limits):
            clipped[i] = np.clip(clipped[i], lower, upper)
        return clipped
    
    def _plan_with_hole_bias(self, start_config: List[float], goal_config: List[float]) -> List[List[float]]:
        """带洞口偏向的规划（用于穿越洞口）"""
        # 临时增加洞口偏向率（增加到原来的2倍）
        original_rate = self.hole_strategy.hole_bias_rate
        self.hole_strategy.hole_bias_rate = min(1.0, original_rate * 2)
        
        try:
            path = self.plan(start_config, goal_config)
        finally:
            # 恢复原始偏向率
            self.hole_strategy.hole_bias_rate = original_rate
        
        return path

    def plan_auto(self, start_config: List[float], goal_config: List[float]) -> List[List[float]]:
        """根据配置选择是否强制穿洞；默认进行通用避障路径规划。"""
        if self.enforce_hole:
            return self.plan_through_hole(start_config, goal_config)
        return self.plan(start_config, goal_config)
