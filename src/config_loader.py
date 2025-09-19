import json
import os
from pathlib import Path
from typing import Dict, Any, Optional

# 配置验证常量
COORDINATE_DIMENSION = 3  # 3D坐标维度

class ConfigLoader:
    _instance: Optional['ConfigLoader'] = None
    _config: Optional[Dict[str, Any]] = None
    
    def __new__(cls, config_path: str = "config.json"):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance
    
    def __init__(self, config_path: str = "config.json"):
        if self._config is None:
            # Normalize config path: if relative, resolve against project root (main.py directory)
            project_root = Path(__file__).resolve().parents[1]  # .../RoboticArmTest
            cfg_path = Path(config_path)
            if not cfg_path.is_absolute():
                cfg_path = (project_root / cfg_path).resolve()
            self.config_path = str(cfg_path)
            self.load_config()
            self.validate_config()
    
    def load_config(self) -> None:
        if not os.path.exists(self.config_path):
            raise FileNotFoundError(f"Configuration file not found: {self.config_path}")
        
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                self._config = json.load(f)
                # Normalize paths that may be relative in config: resolve relative to config file dir
                cfg_dir = Path(self.config_path).parent
                robot_cfg = self._config.get('robot', {})
                model_path = robot_cfg.get('model_path')
                if isinstance(model_path, str) and model_path:
                    mp = Path(model_path)
                    if not mp.is_absolute():
                        robot_cfg['model_path'] = str((cfg_dir / mp).resolve())
                    else:
                        robot_cfg['model_path'] = str(mp)
                self._config['robot'] = robot_cfg
        except json.JSONDecodeError as e:
            raise ValueError(f"Invalid JSON format in config file: {e}")
        except Exception as e:
            raise RuntimeError(f"Failed to load config file: {e}")
    
    def validate_config(self) -> None:
        required_sections = ['robot', 'wall', 'hole', 'task_points', 'transport_object', 'simulation']
        
        for section in required_sections:
            if section not in self._config:
                raise ValueError(f"Missing required config section: {section}")
        
        self._validate_robot_config()
        self._validate_wall_config()
        self._validate_hole_config()
        self._validate_task_points()
        self._validate_transport_object_config()
        self._validate_simulation_config()
    
    def _validate_robot_config(self) -> None:
        robot_config = self._config['robot']
        
        if 'model_path' not in robot_config:
            raise ValueError("Robot config missing model_path")
        
        model_path = robot_config['model_path']
        if not os.path.exists(model_path):
            raise FileNotFoundError(f"Robot model file not found: {model_path}")
        
        if 'base_position' not in robot_config or len(robot_config['base_position']) != COORDINATE_DIMENSION:
            raise ValueError(f"Robot base_position must contain {COORDINATE_DIMENSION} coordinate values")
        
        if 'base_orientation' not in robot_config or len(robot_config['base_orientation']) != COORDINATE_DIMENSION:
            raise ValueError(f"Robot base_orientation must contain {COORDINATE_DIMENSION} angle values")
    
    def _validate_wall_config(self) -> None:
        wall_config = self._config['wall']
        
        if 'position' not in wall_config or len(wall_config['position']) != COORDINATE_DIMENSION:
            raise ValueError(f"Wall position must contain {COORDINATE_DIMENSION} coordinate values")
        
        if 'dimensions' not in wall_config:
            raise ValueError("Wall config missing dimensions")
        
        dimensions = wall_config['dimensions']
        required_dims = ['width', 'height', 'thickness']
        for dim in required_dims:
            if dim not in dimensions:
                raise ValueError(f"Wall dimensions missing {dim}")
            if dimensions[dim] <= 0:
                raise ValueError(f"Wall {dim} must be greater than 0")
    
    def _validate_hole_config(self) -> None:
        hole_config = self._config['hole']
        
        if 'position_relative_to_wall' not in hole_config or len(hole_config['position_relative_to_wall']) != COORDINATE_DIMENSION:
            raise ValueError(f"Hole position_relative_to_wall must contain {COORDINATE_DIMENSION} coordinate values")
        
        if 'dimensions' not in hole_config:
            raise ValueError("Hole config missing dimensions")
        
        dimensions = hole_config['dimensions']
        for dim in ['width', 'height']:
            if dim not in dimensions:
                raise ValueError(f"Hole dimensions missing {dim}")
            if dimensions[dim] <= 0:
                raise ValueError(f"Hole {dim} must be greater than 0")
    
    def _validate_task_points(self) -> None:
        task_points = self._config['task_points']
        
        for point_name in ['point_A', 'point_B']:
            if point_name not in task_points:
                raise ValueError(f"Task points missing {point_name}")
            
            point = task_points[point_name]
            if 'position' not in point or len(point['position']) != COORDINATE_DIMENSION:
                raise ValueError(f"{point_name} position must contain {COORDINATE_DIMENSION} coordinate values")
    
    def _validate_transport_object_config(self) -> None:
        obj_config = self._config['transport_object']
        
        if 'initial_position' not in obj_config or len(obj_config['initial_position']) != COORDINATE_DIMENSION:
            raise ValueError(f"Transport object initial_position must contain {COORDINATE_DIMENSION} coordinate values")
        
        if 'dimensions' not in obj_config:
            raise ValueError("Transport object config missing dimensions")
        
        dimensions = obj_config['dimensions']
        for dim in ['width', 'height', 'depth']:
            if dim not in dimensions:
                raise ValueError(f"Transport object dimensions missing {dim}")
            if dimensions[dim] <= 0:
                raise ValueError(f"Transport object {dim} must be greater than 0")
        
        if 'mass' not in obj_config or obj_config['mass'] <= 0:
            raise ValueError("Transport object mass must be greater than 0")
    
    def _validate_simulation_config(self) -> None:
        sim_config = self._config['simulation']
        
        if 'timestep' not in sim_config or sim_config['timestep'] <= 0:
            raise ValueError("Simulation timestep must be greater than 0")
        
        if 'gravity' not in sim_config or len(sim_config['gravity']) != COORDINATE_DIMENSION:
            raise ValueError(f"Simulation gravity must contain {COORDINATE_DIMENSION} components")
    
    def get_robot_config(self) -> Dict[str, Any]:
        return self._config['robot'].copy()
    
    def get_wall_config(self) -> Dict[str, Any]:
        return self._config['wall'].copy()
    
    def get_hole_config(self) -> Dict[str, Any]:
        return self._config['hole'].copy()
    
    def get_task_points(self) -> Dict[str, Any]:
        return self._config['task_points'].copy()
    
    def get_transport_object_config(self) -> Dict[str, Any]:
        return self._config['transport_object'].copy()
    
    def get_simulation_config(self) -> Dict[str, Any]:
        return self._config['simulation'].copy()
    
    def get_full_config(self) -> Dict[str, Any]:
        return self._config.copy()