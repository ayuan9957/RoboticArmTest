import pybullet as p
import pybullet_data
from typing import Dict, List, Any, Optional, Tuple
from ..config_loader import ConfigLoader

# 任务标记参数常量
TASK_MARKER_RADIUS = 0.05  # 任务标记球体半径（米）


class Environment:
    def __init__(self, config_loader: ConfigLoader, physics_client: int):
        self.config_loader = config_loader
        self.physics_client = physics_client
        
        # Get configurations
        self.wall_config = config_loader.get_wall_config()
        self.hole_config = config_loader.get_hole_config()
        self.transport_object_config = config_loader.get_transport_object_config()
        self.simulation_config = config_loader.get_simulation_config()
        
        # Environment object IDs
        self.wall_id: Optional[int] = None
        self.transport_object_id: Optional[int] = None
        self.ground_plane_id: Optional[int] = None
        self._wall_part_ids: List[int] = []  # 记录所有墙体部件ID
        self.task_marker_ids: Dict[str, int] = {}  # 存储A/B点标记ID
        
    def setup_simulation(self) -> None:
        """Setup basic simulation environment"""
        # Set additional search path for pybullet data
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        
        # Set gravity
        gravity = self.simulation_config['gravity']
        p.setGravity(gravity[0], gravity[1], gravity[2], physicsClientId=self.physics_client)
        
        # Set time step
        timestep = self.simulation_config['timestep']
        p.setTimeStep(timestep, physicsClientId=self.physics_client)
        
        # Set real time simulation
        real_time = self.simulation_config.get('real_time', False)
        if real_time:
            p.setRealTimeSimulation(1, physicsClientId=self.physics_client)
        else:
            p.setRealTimeSimulation(0, physicsClientId=self.physics_client)
    
    def create_ground_plane(self) -> int:
        """Create ground plane"""
        self.ground_plane_id = p.loadURDF(
            "plane.urdf",
            physicsClientId=self.physics_client
        )
        return self.ground_plane_id
    
    def _clear_wall(self) -> None:
        """Clear existing wall parts before creating new ones"""
        if self._wall_part_ids:
            for body_id in self._wall_part_ids:
                try:
                    p.removeBody(body_id, physicsClientId=self.physics_client)
                except:
                    pass  # Body might already be removed
        self._wall_part_ids = []
        self.wall_id = None
    
    def _clear_task_markers(self) -> None:
        """Clear existing task markers"""
        for marker_id in self.task_marker_ids.values():
            try:
                p.removeBody(marker_id, physicsClientId=self.physics_client)
            except:
                pass  # Marker might already be removed
        self.task_marker_ids.clear()
    
    def create_wall_with_hole(self) -> List[int]:
        """Create wall with hole using:
           - Top/Bottom: full wall width
           - Left/Right: only over the hole height
        """
        # Clear existing wall parts first
        self._clear_wall()
        
        wall_pos = self.wall_config['position']  # [x, y, z] - 墙体底部中心
        wall_dims = self.wall_config['dimensions']
        hole_dims = self.hole_config['dimensions']
        hole_pos_rel = self.hole_config['position_relative_to_wall']
        
        # Calculate wall dimensions
        wall_width = float(wall_dims['width'])
        wall_height = float(wall_dims['height'])
        wall_thickness = float(wall_dims['thickness'])
        
        # Calculate hole dimensions
        hole_width = float(hole_dims['width'])
        hole_height = float(hole_dims['height'])
        
        # Wall color
        wall_color = self.wall_config.get('material', {}).get('color', [0.8, 0.8, 0.8, 1.0])
        
        # Calculate absolute hole center position
        hole_center = [
            wall_pos[0] + hole_pos_rel[0],
            wall_pos[1] + hole_pos_rel[1],
            wall_pos[2] + wall_height/2 + hole_pos_rel[2]  # 默认洞口在墙体中心高度
        ]
        
        # Calculate hole boundaries
        hole_top = hole_center[2] + hole_height/2
        hole_bottom = hole_center[2] - hole_height/2
        
        # Calculate wall boundaries
        wall_top = wall_pos[2] + wall_height
        wall_bottom = wall_pos[2]
        
        
        # Calculate part dimensions
        bottom_height = max(0.0, hole_bottom - wall_bottom)
        top_height = max(0.0, wall_top - hole_top)
        side_width = max(0.0, (wall_width - hole_width) / 2)
        
        wall_parts = []
        
        # 1) Bottom part - FULL WIDTH
        if bottom_height > 0:
            bottom_pos = [
                wall_pos[0],
                wall_pos[1],
                wall_bottom + bottom_height/2
            ]
            bottom_id = self._create_box(
                [wall_width/2, wall_thickness/2, bottom_height/2],
                bottom_pos,
                wall_color
            )
            wall_parts.append(bottom_id)
        
        # 2) Top part - FULL WIDTH
        if top_height > 0:
            top_pos = [
                wall_pos[0],
                wall_pos[1],
                hole_top + top_height/2
            ]
            top_id = self._create_box(
                [wall_width/2, wall_thickness/2, top_height/2],
                top_pos,
                wall_color
            )
            wall_parts.append(top_id)
        
        # 3) Left part - HOLE HEIGHT ONLY
        if side_width > 0 and hole_height > 0:
            left_pos = [
                wall_pos[0] - (hole_width/2 + side_width/2),
                wall_pos[1],
                hole_center[2]
            ]
            left_id = self._create_box(
                [side_width/2, wall_thickness/2, hole_height/2],
                left_pos,
                wall_color
            )
            wall_parts.append(left_id)
        
        # 4) Right part - HOLE HEIGHT ONLY
        if side_width > 0 and hole_height > 0:
            right_pos = [
                wall_pos[0] + (hole_width/2 + side_width/2),
                wall_pos[1],
                hole_center[2]
            ]
            right_id = self._create_box(
                [side_width/2, wall_thickness/2, hole_height/2],
                right_pos,
                wall_color
            )
            wall_parts.append(right_id)
        
        # Store wall parts and set main wall ID
        self._wall_part_ids = wall_parts
        if wall_parts:
            self.wall_id = wall_parts[0]
        
        return wall_parts
    
    def _create_box(self, half_extents: List[float], position: List[float], color: List[float]) -> int:
        """Create a box collision shape and body"""
        # Create collision shape
        collision_shape = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=half_extents,
            physicsClientId=self.physics_client
        )
        
        # Create visual shape
        visual_shape = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=half_extents,
            rgbaColor=color,
            physicsClientId=self.physics_client
        )
        
        # Create multi-body
        body_id = p.createMultiBody(
            baseMass=0,  # Static object
            baseCollisionShapeIndex=collision_shape,
            baseVisualShapeIndex=visual_shape,
            basePosition=position,
            physicsClientId=self.physics_client
        )
        
        return body_id
    
    def create_transport_object(self) -> int:
        """Create the object to be transported - visual only, no physics"""
        obj_config = self.transport_object_config

        # Get object parameters
        initial_pos = obj_config['initial_position']
        dimensions = obj_config['dimensions']
        shape = obj_config.get('shape', 'cube')
        color = obj_config.get('material', {}).get('color', [1.0, 0.0, 0.0, 1.0])

        if shape == 'cube':
            # Create cube - VISUAL ONLY
            half_extents = [
                dimensions['width'] / 2,
                dimensions['height'] / 2,
                dimensions['depth'] / 2
            ]

            visual_shape = p.createVisualShape(
                p.GEOM_BOX,
                halfExtents=half_extents,
                rgbaColor=color,
                physicsClientId=self.physics_client
            )
        else:
            raise ValueError(f"Unsupported transport object shape: {shape}")

        # Create multi-body - NO COLLISION, NO MASS
        self.transport_object_id = p.createMultiBody(
            baseMass=0,  # No mass - static object
            baseCollisionShapeIndex=-1,  # NO COLLISION
            baseVisualShapeIndex=visual_shape,
            basePosition=initial_pos,
            physicsClientId=self.physics_client
        )

        return self.transport_object_id
    
    def setup_environment(self) -> Dict[str, Any]:
        """Setup complete environment and return object IDs"""
        # Setup basic simulation parameters
        self.setup_simulation()
        
        # Create ground plane
        ground_id = self.create_ground_plane()
        
        # Create wall with hole
        wall_parts = self.create_wall_with_hole()
        
        # Create transport object
        transport_obj_id = self.create_transport_object()
        
        # Create task point markers
        task_markers = self.create_task_markers()
        
        return {
            'ground_plane_id': ground_id,
            'wall_parts': wall_parts,
            'transport_object_id': transport_obj_id,
            'task_markers': task_markers
        }
    
    def get_transport_object_pose(self) -> Tuple[List[float], List[float]]:
        """Get current pose of transport object"""
        if self.transport_object_id is None:
            raise RuntimeError("Transport object not created")
        
        pos, orient = p.getBasePositionAndOrientation(
            self.transport_object_id,
            physicsClientId=self.physics_client
        )
        
        return list(pos), list(orient)
    
    def set_transport_object_pose(self, position: List[float], orientation: List[float] = None) -> None:
        """Set pose of transport object"""
        if self.transport_object_id is None:
            raise RuntimeError("Transport object not created")
        
        if orientation is None:
            orientation = [0, 0, 0, 1]  # Default quaternion
        
        p.resetBasePositionAndOrientation(
            self.transport_object_id,
            position,
            orientation,
            physicsClientId=self.physics_client
        )
    
    def check_collision(self, body_a: int, body_b: int = None) -> bool:
        """Check collision between bodies"""
        if body_b is None:
            # Check collision with any other body
            contact_points = p.getContactPoints(
                bodyA=body_a,
                physicsClientId=self.physics_client
            )
        else:
            # Check collision between specific bodies
            contact_points = p.getContactPoints(
                bodyA=body_a,
                bodyB=body_b,
                physicsClientId=self.physics_client
            )
        
        return len(contact_points) > 0
    
    def get_hole_info(self) -> Dict[str, Any]:
        """Get hole information for path planning"""
        wall_pos = self.wall_config['position']
        hole_pos_rel = self.hole_config['position_relative_to_wall']
        hole_dims = self.hole_config['dimensions']

        # Align with create_wall_with_hole(): hole center sits at wall mid-height by default
        wall_height = float(self.wall_config['dimensions']['height'])

        # Calculate absolute hole position (center)
        hole_center = [
            wall_pos[0] + hole_pos_rel[0],
            wall_pos[1] + hole_pos_rel[1],
            wall_pos[2] + wall_height / 2.0 + hole_pos_rel[2]
        ]
        
        return {
            'center': hole_center,
            'dimensions': hole_dims,
            'shape': self.hole_config.get('shape', 'rectangle')
        }
    
    def get_wall_info(self) -> Dict[str, Any]:
        """Get wall information for path planning"""
        return {
            'position': self.wall_config['position'],
            'dimensions': self.wall_config['dimensions']
        }
    
    def create_task_markers(self) -> Dict[str, int]:
        """Create visual markers for task points A and B"""
        # Clear existing markers
        self._clear_task_markers()

        # Get task points from config
        task_points = self.config_loader.get_task_points()
        point_a_pos = task_points['point_A']['position']
        point_b_pos = task_points['point_B']['position']

        # Create point A marker (green sphere) - NO COLLISION
        a_visual = p.createVisualShape(
            p.GEOM_SPHERE,
            radius=TASK_MARKER_RADIUS,
            rgbaColor=[0.0, 1.0, 0.0, 0.8],  # Semi-transparent green
            physicsClientId=self.physics_client
        )
        a_id = p.createMultiBody(
            baseMass=0,  # Static object
            baseCollisionShapeIndex=-1,  # NO COLLISION SHAPE
            baseVisualShapeIndex=a_visual,
            basePosition=point_a_pos,
            physicsClientId=self.physics_client
        )
        self.task_marker_ids['point_A'] = a_id

        # Create point B marker (red sphere) - NO COLLISION
        b_visual = p.createVisualShape(
            p.GEOM_SPHERE,
            radius=TASK_MARKER_RADIUS,
            rgbaColor=[1.0, 0.0, 0.0, 0.8],  # Semi-transparent red
            physicsClientId=self.physics_client
        )
        b_id = p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=-1,  # NO COLLISION SHAPE
            baseVisualShapeIndex=b_visual,
            basePosition=point_b_pos,
            physicsClientId=self.physics_client
        )
        self.task_marker_ids['point_B'] = b_id

        return self.task_marker_ids
    
    def reset_environment(self) -> None:
        """Reset environment to initial state - restore to program startup state"""
        # 重新加载配置文件，确保使用最新的配置
        self.config_loader = ConfigLoader()
        
        # 更新所有配置到初始状态
        self.wall_config = self.config_loader.get_wall_config()
        self.hole_config = self.config_loader.get_hole_config()
        self.transport_object_config = self.config_loader.get_transport_object_config()
        self.simulation_config = self.config_loader.get_simulation_config()
        
        # 清理现有环境对象
        self.cleanup()
        
        # 重新设置环境到初始状态
        self.setup_environment()
        
        # 重置运输物体到初始位置（如果存在）
        if self.transport_object_id is not None:
            initial_pos = self.transport_object_config['initial_position']
            p.resetBasePositionAndOrientation(
                self.transport_object_id,
                initial_pos,
                [0, 0, 0, 1],  # 初始姿态（无旋转）
                physicsClientId=self.physics_client
            )
            # 重置物体速度为零
            p.resetBaseVelocity(
                self.transport_object_id,
                [0, 0, 0],  # 线速度
                [0, 0, 0],  # 角速度
                physicsClientId=self.physics_client
            )
    
    
    def cleanup(self) -> None:
        """Clean up environment objects"""
        # Clean up task markers first
        self._clear_task_markers()
        
        # Clean up wall parts
        self._clear_wall()
        
        objects_to_remove = []
        
        if self.transport_object_id is not None:
            objects_to_remove.append(self.transport_object_id)
        
        if self.ground_plane_id is not None:
            objects_to_remove.append(self.ground_plane_id)
        
        for obj_id in objects_to_remove:
            try:
                # 检查物体是否仍然存在于仿真中
                try:
                    p.getBodyInfo(obj_id, physicsClientId=self.physics_client)
                    # 如果没有异常，说明物体存在，可以安全删除
                    p.removeBody(obj_id, physicsClientId=self.physics_client)
                except:
                    # 物体不存在或已被删除，跳过
                    pass
            except:
                pass  # Object might already be removed
        
        # 重置ID状态
        self.transport_object_id = None
        self.ground_plane_id = None
