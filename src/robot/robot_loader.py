import pybullet as p
import os
from typing import Dict, List, Tuple, Any, Optional
from ..config_loader import ConfigLoader


class RobotLoader:
    def __init__(self, config_loader: ConfigLoader, physics_client: int):
        self.config_loader = config_loader
        self.physics_client = physics_client
        self.robot_id: Optional[int] = None
        self.num_joints: int = 0
        self.joint_indices: List[int] = []
        self.joint_info: Dict[int, Dict[str, Any]] = {}
        self.link_info: Dict[int, Dict[str, Any]] = {}
        self.joint_name_to_index: Dict[str, int] = {}
        self.end_effector_index: Optional[int] = None
        
        # Get robot configuration
        self.robot_config = config_loader.get_robot_config()
        self.base_position = self.robot_config['base_position']
        self.base_orientation = self.robot_config['base_orientation']
        
        # Get expected DOF from config if available
        self.expected_dof = self.robot_config.get('dof', None)
        
    def load_robot(self) -> int:
        """Load robot URDF model into pybullet simulation"""
        # 如果已有机器人，先检查是否存在再删除
        if self.robot_id is not None:
            try:
                # 检查机器人是否仍然存在于仿真中
                p.getBodyInfo(self.robot_id, physicsClientId=self.physics_client)
                # 如果没有异常，说明机器人存在，可以安全删除
                p.removeBody(self.robot_id, physicsClientId=self.physics_client)
            except:
                # 机器人不存在或已被删除，跳过
                pass
            finally:
                # 重置机器人ID状态
                self.robot_id = None
        
        model_path = self.robot_config['model_path']
        
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"Robot URDF file not found: {model_path}")
        
        # Convert RPY to quaternion for pybullet
        base_orientation_quat = p.getQuaternionFromEuler(self.base_orientation)
        
        # Load URDF model (fixed base avoids floating/"flying" during planning)
        self.robot_id = p.loadURDF(
            model_path,
            basePosition=self.base_position,
            baseOrientation=base_orientation_quat,
            useFixedBase=True,
            physicsClientId=self.physics_client
        )
        
        if self.robot_id is None:
            raise RuntimeError(f"Failed to load robot URDF: {model_path}")
        
        # Parse robot structure
        self._parse_robot_structure()
        
        # Validate robot DOF if specified in config
        if self.expected_dof is not None:
            if len(self.joint_indices) != self.expected_dof:
                raise ValueError(f"Expected {self.expected_dof} DOF robot, found {len(self.joint_indices)} controllable joints")
        
        # Set initial joint positions if available in config
        self.reset_robot()
        
        return self.robot_id
    
    def _parse_robot_structure(self) -> None:
        """Parse robot structure and extract joint/link information"""
        self.num_joints = p.getNumJoints(self.robot_id, physicsClientId=self.physics_client)
        
        self.joint_indices = []
        self.joint_info = {}
        self.link_info = {}
        self.joint_name_to_index = {}
        
        for joint_index in range(self.num_joints):
            joint_info = p.getJointInfo(self.robot_id, joint_index, physicsClientId=self.physics_client)
            
            joint_name = joint_info[1].decode('utf-8')
            joint_type = joint_info[2]
            
            # Store joint information
            self.joint_info[joint_index] = {
                'name': joint_name,
                'type': joint_type,
                'lower_limit': joint_info[8],
                'upper_limit': joint_info[9],
                'max_force': joint_info[10],
                'max_velocity': joint_info[11],
                'axis': joint_info[13]
            }
            
            self.joint_name_to_index[joint_name] = joint_index
            
            # Only include revolute and prismatic joints as controllable
            if joint_type in [p.JOINT_REVOLUTE, p.JOINT_PRISMATIC]:
                self.joint_indices.append(joint_index)
        
        # Find end effector (last link)
        if self.num_joints > 0:
            self.end_effector_index = self.num_joints - 1
        
    def get_joint_states(self) -> Dict[str, Dict[str, float]]:
        """Get current states of all controllable joints"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        joint_states = {}
        
        for joint_index in self.joint_indices:
            try:
                state = p.getJointState(self.robot_id, joint_index, physicsClientId=self.physics_client)
                joint_name = self.joint_info[joint_index]['name']
                
                joint_states[joint_name] = {
                    'position': state[0],
                    'velocity': state[1],
                    'reaction_forces': state[2],
                    'applied_torque': state[3]
                }
            except Exception as e:
                raise RuntimeError(f"Failed to get state for joint {joint_index} (total joints: {self.num_joints}, controllable: {len(self.joint_indices)}): {e}")
            
        return joint_states
    
    def get_joint_limits(self) -> Dict[str, Tuple[float, float]]:
        """Get joint limits for all controllable joints"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        joint_limits = {}
        
        for joint_index in self.joint_indices:
            joint_name = self.joint_info[joint_index]['name']
            lower_limit = self.joint_info[joint_index]['lower_limit']
            upper_limit = self.joint_info[joint_index]['upper_limit']
            
            joint_limits[joint_name] = (lower_limit, upper_limit)
            
        return joint_limits
    
    def get_end_effector_pose(self) -> Tuple[List[float], List[float]]:
        """Get end effector pose (position and orientation)"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        if self.end_effector_index is None:
            raise RuntimeError("End effector not identified")
        
        link_state = p.getLinkState(
            self.robot_id, 
            self.end_effector_index, 
            physicsClientId=self.physics_client
        )
        
        position = list(link_state[0])
        orientation = list(link_state[1])
        
        return position, orientation
    
    def get_link_state(self, link_index: int) -> Dict[str, Any]:
        """Get state of a specific link"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        link_state = p.getLinkState(
            self.robot_id, 
            link_index, 
            physicsClientId=self.physics_client
        )
        
        return {
            'position': list(link_state[0]),
            'orientation': list(link_state[1]),
            'local_inertial_position': list(link_state[2]),
            'local_inertial_orientation': list(link_state[3]),
            'world_position': list(link_state[4]),
            'world_orientation': list(link_state[5])
        }
    
    def set_joint_positions(self, joint_positions: List[float]) -> None:
        """Set target positions for all controllable joints"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        if len(joint_positions) != len(self.joint_indices):
            raise ValueError(f"Expected {len(self.joint_indices)} joint positions, got {len(joint_positions)}")
        
        # Validate joint positions
        if not self.validate_joint_positions(joint_positions):
            raise ValueError("Joint positions exceed limits")
        
        # Set joint positions with adequate force (use URDF max_force if available; fallback to config)
        try:
            exec_cfg = self.config_loader.get_full_config()['path_planning']['execution']
            default_force = float(exec_cfg.get('motor_max_force'))
        except Exception:
            raise ValueError("Config missing required 'path_planning.execution.motor_max_force' setting")

        for i, joint_index in enumerate(self.joint_indices):
            force = float(self.joint_info[joint_index].get('max_force', 0.0) or 0.0)
            if force <= 0.0:
                force = default_force
            p.setJointMotorControl2(
                self.robot_id,
                joint_index,
                p.POSITION_CONTROL,
                targetPosition=joint_positions[i],
                force=force,
                physicsClientId=self.physics_client
            )
    
    def set_joint_velocities(self, joint_velocities: List[float]) -> None:
        """Set target velocities for all controllable joints"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        if len(joint_velocities) != len(self.joint_indices):
            raise ValueError(f"Expected {len(self.joint_indices)} joint velocities, got {len(joint_velocities)}")
        
        # Set joint velocities
        for i, joint_index in enumerate(self.joint_indices):
            p.setJointMotorControl2(
                self.robot_id,
                joint_index,
                p.VELOCITY_CONTROL,
                targetVelocity=joint_velocities[i],
                physicsClientId=self.physics_client
            )
    
    def reset_robot(self) -> None:
        """Reset robot to initial configuration"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        # Get initial positions from config or use zeros
        initial_positions = self.robot_config.get('initial_joint_positions', [0.0] * len(self.joint_indices))
        
        # Ensure initial positions list matches joint count
        if len(initial_positions) != len(self.joint_indices):
            initial_positions = [0.0] * len(self.joint_indices)
        
        for i, joint_index in enumerate(self.joint_indices):
            p.resetJointState(
                self.robot_id,
                joint_index,
                initial_positions[i],
                physicsClientId=self.physics_client
            )
            # 激活位置控制防止重力导致机械臂倒塌
            p.setJointMotorControl2(
                self.robot_id,
                joint_index,
                p.POSITION_CONTROL,
                targetPosition=initial_positions[i],
                physicsClientId=self.physics_client
            )
    
    def validate_joint_positions(self, positions: List[float]) -> bool:
        """Validate if joint positions are within limits"""
        if len(positions) != len(self.joint_indices):
            return False
        
        for i, joint_index in enumerate(self.joint_indices):
            lower_limit = self.joint_info[joint_index]['lower_limit']
            upper_limit = self.joint_info[joint_index]['upper_limit']
            
            # Skip validation for unlimited joints
            if lower_limit == 0.0 and upper_limit == -1.0:
                continue
                
            if positions[i] < lower_limit or positions[i] > upper_limit:
                return False
                
        return True
    
    def check_self_collision(self) -> bool:
        """Check if robot has self-collision"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        # Get contact points for self-collision detection
        contact_points = p.getContactPoints(
            bodyA=self.robot_id,
            bodyB=self.robot_id,
            physicsClientId=self.physics_client
        )
        
        return len(contact_points) > 0
    
    def get_joint_names(self) -> List[str]:
        """Get names of all controllable joints"""
        return [self.joint_info[idx]['name'] for idx in self.joint_indices]
    
    def get_joint_info(self) -> Dict[int, Dict[str, Any]]:
        """Get complete joint information"""
        return self.joint_info.copy()
    
    def get_robot_id(self) -> Optional[int]:
        """Get pybullet robot ID"""
        return self.robot_id
    
    def get_dof(self) -> int:
        """Get number of degrees of freedom"""
        return len(self.joint_indices)
    
    def enable_torque_control(self) -> None:
        """Switch to torque control mode"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        for joint_index in self.joint_indices:
            p.setJointMotorControl2(
                self.robot_id,
                joint_index,
                p.TORQUE_CONTROL,
                force=0,
                physicsClientId=self.physics_client
            )
    
    def enable_position_control(self) -> None:
        """Switch to position control mode"""
        if self.robot_id is None:
            raise RuntimeError("Robot not loaded. Call load_robot() first.")
        
        # Get current positions
        current_states = self.get_joint_states()
        current_positions = [state['position'] for state in current_states.values()]
        
        # Set position control with current positions as targets
        self.set_joint_positions(current_positions)
