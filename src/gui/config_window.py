import tkinter as tk
from tkinter import ttk, messagebox
import json
from pathlib import Path
from typing import Dict, Any, Callable, Tuple, List, Optional
# 新增：装配配置页面（可装配机械臂并加载到 Bullet）
from .assembly_config_gui import AssemblyConfigGUI
from .ui_utils import UIConstants, UIBuilder, ErrorHandler


class ConfigWindow:
    def __init__(self, parent, config_path: str = "config.json", on_apply_callback: Optional[Callable[..., None]] = None):
        self.parent = parent
        # Normalize config path: resolve relative to project root (main.py directory)
        project_root = Path(__file__).resolve().parents[2]  # .../RoboticArmTest
        cfg_path = Path(config_path)
        if not cfg_path.is_absolute():
            cfg_path = (project_root / cfg_path).resolve()
        self.config_path = str(cfg_path)
        self.on_apply_callback = on_apply_callback
        self.window = None
        self.config_data: Dict[str, Any] = {}
        self.entry_widgets: Dict[str, tk.Entry] = {}
        # Ensure tk variables initialized
        self.real_time_var = tk.BooleanVar(value=False)
        
        # Load current configuration
        self.load_config()
        
    def load_config(self):
        """Load configuration from file"""
        try:
            with open(self.config_path, 'r', encoding='utf-8') as f:
                self.config_data = json.load(f)
                # Normalize robot.model_path relative to config file directory
                cfg_dir = Path(self.config_path).parent
                robot_cfg = self.config_data.get('robot', {})
                mp = robot_cfg.get('model_path')
                if isinstance(mp, str) and mp:
                    mp_path = Path(mp)
                    robot_cfg['model_path'] = str((cfg_dir / mp_path).resolve() if not mp_path.is_absolute() else mp_path)
                self.config_data['robot'] = robot_cfg
        except Exception as e:
            # Follow fail-fast principle - raise exception instead of hiding it
            raise RuntimeError(f"从 {self.config_path} 加载配置失败: {e}")
    
    def save_config(self):
        """Save configuration to file"""
        try:
            with open(self.config_path, 'w', encoding='utf-8') as f:
                json.dump(self.config_data, f, indent=2, ensure_ascii=False)
            return True
        except Exception as e:
            # Log error but allow UI to handle it
            raise RuntimeError(f"保存配置到 {self.config_path} 失败: {e}")
    
    def show(self):
        """Show configuration window"""
        if self.window and self.window.winfo_exists():
            self.window.lift()
            return
        
        self.window = tk.Toplevel(self.parent)
        self.window.title("配置管理")
        self.window.geometry(UIConstants.CONFIG_WINDOW_SIZE)
        
        # Create notebook for tabs
        notebook = ttk.Notebook(self.window)
        notebook.pack(fill=tk.BOTH, expand=True, padx=UIConstants.PADDING["medium"], pady=UIConstants.PADDING["medium"])
        
        # Arm 标签页 - 置于首位
        arm_tab = ttk.Frame(notebook)
        notebook.add(arm_tab, text="机械臂")
        # 构造一个轻量 main_framework 适配器，尽量从 parent/main window 上获取 p/scene_objects/log_message
        class _Adapter:
            def __init__(self, root_widget, apply_callback):
                self.p = getattr(root_widget, "p", None)
                self.scene_objects = getattr(root_widget, "scene_objects", {}) or {}
                self.log_message = getattr(root_widget, "log_message", lambda msg: None)
                # 提供一个统一的应用配置回调（由 MainWindow 注入）
                self.apply_config = apply_callback if callable(apply_callback) else None
        adapter = _Adapter(self.parent, self.on_apply_callback)
        try:
            self.assembly_gui = AssemblyConfigGUI(arm_tab, adapter)
            self.assembly_gui.get_frame().pack(fill=tk.BOTH, expand=True)
        except Exception as e:
            # 显示错误信息，便于诊断
            err = tk.Label(arm_tab, text=f"加载机械臂页失败: {e}", fg="red")
            err.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

        # 其余标签页
        # self.create_robot_tab(notebook)
        self.create_wall_tab(notebook)
        self.create_hole_tab(notebook)
        self.create_task_points_tab(notebook)
        self.create_transport_object_tab(notebook)
        self.create_simulation_tab(notebook)

        # 默认选中 Arm
        notebook.select(arm_tab)

        # Create buttons frame
        button_frame = tk.Frame(self.window)
        button_frame.pack(fill=tk.X, padx=UIConstants.PADDING["medium"], pady=UIConstants.PADDING["small"])
        
        # Apply button
        apply_btn = UIBuilder.create_button(button_frame, "应用", self.apply_changes, 
                                          color_type="apply", pack_side=tk.LEFT)
        
        # Save button
        save_btn = UIBuilder.create_button(button_frame, "保存到文件", self.save_changes,
                                         color_type="save", pack_side=tk.LEFT)
        
        # Reset button
        reset_btn = UIBuilder.create_button(button_frame, "重置", self.reset_values,
                                          color_type="reset", pack_side=tk.LEFT)
        
        # Close button
        close_btn = UIBuilder.create_ttk_button(button_frame, "关闭", self.window.destroy,
                                              pack_side=tk.RIGHT)
    
    def _create_vector_input(self, parent: tk.Misc, row: int, label: str, key_prefix: str, 
                             values: List[float], labels: Optional[List[str]] = None) -> None:
        """Create vector input fields (x, y, z or custom labels)
        中文显示与内部键名解耦：根据常见标签映射生成键名，避免因本地化破坏数据结构。"""
        if labels is None:
            labels = ["X:", "Y:", "Z:"]
        
        # 标签到键名映射（支持中英文与全/半角冒号）
        lbl2key = {
            "X": "x", "Y": "y", "Z": "z",
            "Roll": "roll", "Pitch": "pitch", "Yaw": "yaw",
            "滚转": "roll", "俯仰": "pitch", "偏航": "yaw",
        }
        
        tk.Label(parent, text=label).grid(row=row, column=0, sticky="e", 
                                         padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        
        for i, (lbl, val) in enumerate(zip(labels, values)):
            tk.Label(parent, text=lbl).grid(row=row + i, column=1, sticky="e", 
                                           padx=UIConstants.PADDING["small"])
            base = str(lbl).rstrip(":：")
            key = lbl2key.get(base, base.lower())
            entry_key = f"{key_prefix}.{key}"
            self.entry_widgets[entry_key] = tk.Entry(parent, width=UIConstants.ENTRY_WIDTH["standard"])
            self.entry_widgets[entry_key].grid(row=row + i, column=2, 
                                              padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
            self.entry_widgets[entry_key].insert(0, str(val))
    
    def _create_title_label(self, parent: tk.Misc, text: str, row: int = 0, 
                           font_type: str = "title") -> None:
        """Create a title label"""
        font = UIConstants.FONTS[font_type] if font_type in UIConstants.FONTS else UIConstants.FONTS["normal"]
        label = tk.Label(parent, text=text, font=font)
        label.grid(row=row, column=0, columnspan=6, pady=UIConstants.PADDING["medium"])
    
    def _get_config_value(self, *keys, default=None):
        """Safely get nested configuration value"""
        value: Any = self.config_data
        for key in keys:
            if isinstance(value, dict):
                value = value.get(key, {})
            else:
                return default
        return value if value != {} else default
    
    def _as_float_vector(self, value: Any, length: int = 3, default: float = 0.0) -> List[float]:
        """将任意配置值转为固定长度的浮点向量"""
        vec: List[float] = []
        if isinstance(value, (list, tuple)):
            for i in range(min(len(value), length)):
                try:
                    vec.append(float(value[i]))
                except Exception:
                    vec.append(default)
        elif isinstance(value, dict):
            # 支持 {'x','y','z'} 或 {'roll','pitch','yaw'}
            key_sets = [['x', 'y', 'z'], ['roll', 'pitch', 'yaw']]
            for keys in key_sets:
                if all(k in value for k in keys[:length]):
                    for k in keys[:length]:
                        try:
                            vec.append(float(value[k]))
                        except Exception:
                            vec.append(default)
                    break
        while len(vec) < length:
            vec.append(default)
        return vec[:length]

    def create_robot_tab(self, notebook):
        """Create robot configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="机器人")
        
        # Title
        self._create_title_label(frame, "机器人配置")
        
        # Model path
        tk.Label(frame, text="模型路径：").grid(row=1, column=0, sticky="e", 
                                                padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.entry_widgets['robot.model_path'] = tk.Entry(frame, width=UIConstants.ENTRY_WIDTH["long"])
        self.entry_widgets['robot.model_path'].grid(row=1, column=1, columnspan=3, 
                                                   padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        rp = self._get_config_value('robot', 'model_path', default='') or ''
        self.entry_widgets['robot.model_path'].insert(0, str(rp))
        
        # Base position
        base_pos_raw = self._get_config_value('robot', 'base_position', default=[0, 0, 0])
        base_pos = self._as_float_vector(base_pos_raw, 3, 0.0)
        self._create_vector_input(frame, 2, "基座位置：", "robot.base_position", base_pos)
        
        # Base orientation
        base_orient_raw = self._get_config_value('robot', 'base_orientation', default=[0, 0, 0])
        base_orient = self._as_float_vector(base_orient_raw, 3, 0.0)
        self._create_vector_input(frame, 5, "基座姿态：", "robot.base_orientation", 
                                 base_orient, labels=["滚转:", "俯仰:", "偏航:"])
    
    def _create_dimension_inputs(self, parent: tk.Misc, row: int, key_prefix: str,
                                dimensions: Dict[str, float], dim_names: List[str]) -> None:
        """Create dimension input fields（中文显示，内部键保持英文）"""
        tk.Label(parent, text="尺寸：").grid(row=row, column=0, sticky="e", 
                                                 padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        
        for i, dim_name in enumerate(dim_names):
            disp = {"width": "宽度", "height": "高度", "thickness": "厚度", "depth": "深度"}.get(dim_name, dim_name)
            tk.Label(parent, text=f"{disp}：").grid(row=row + i, column=1, sticky="e", 
                                                                    padx=UIConstants.PADDING["small"])
            entry_key = f"{key_prefix}.{dim_name}"
            self.entry_widgets[entry_key] = tk.Entry(parent, width=UIConstants.ENTRY_WIDTH["standard"])
            self.entry_widgets[entry_key].grid(row=row + i, column=2, 
                                              padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
            # Get default value from config or use 0
            default_val = dimensions.get(dim_name, 0.0)
            self.entry_widgets[entry_key].insert(0, str(default_val))
    
    def create_wall_tab(self, notebook):
        """Create wall configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="墙体")
        
        # Title
        self._create_title_label(frame, "墙体配置")
        
        # Wall position
        wall_pos_raw = self._get_config_value('wall', 'position', default=[2.0, 0.0, 1.0])
        wall_pos = self._as_float_vector(wall_pos_raw, 3, 0.0)
        self._create_vector_input(frame, 1, "位置：", "wall.position", wall_pos)
        
        # Wall dimensions
        wall_dims = self._get_config_value('wall', 'dimensions', default={}) or {}
        # Set defaults if not in config
        wall_dims.setdefault('width', 3.0)
        wall_dims.setdefault('height', 2.5)
        wall_dims.setdefault('thickness', 0.2)
        self._create_dimension_inputs(frame, 4, "wall.dimensions", wall_dims, 
                                     ['width', 'height', 'thickness'])
    
    def create_hole_tab(self, notebook):
        """Create hole configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="孔洞")
        
        # Title
        self._create_title_label(frame, "孔洞配置")
        
        # Hole position relative to wall
        hole_pos_raw = self._get_config_value('hole', 'position_relative_to_wall', default=[0, 0, 0])
        hole_pos = self._as_float_vector(hole_pos_raw, 3, 0.0)
        self._create_vector_input(frame, 1, "（相对墙体）位置：", "hole.position", hole_pos)
        
        # Hole dimensions
        hole_dims = self._get_config_value('hole', 'dimensions', default={}) or {}
        hole_dims.setdefault('width', 0.6)
        hole_dims.setdefault('height', 0.6)
        self._create_dimension_inputs(frame, 4, "hole.dimensions", hole_dims, ['width', 'height'])
    
    def _create_horizontal_vector_input(self, parent: tk.Misc, row: int, label: str, 
                                       key_prefix: str, values: List[float]) -> None:
        """Create horizontal vector input fields (for compact layout)
        中文显示与内部键名解耦。"""
        labels = ["X:", "Y:", "Z:"]
        keys = ['x', 'y', 'z']
        
        for i, (lbl, val, key) in enumerate(zip(labels, values, keys)):
            tk.Label(parent, text=lbl).grid(row=row, column=i*2, sticky="e", 
                                           padx=UIConstants.PADDING["small"])
            entry_key = f"{key_prefix}.{key}"
            self.entry_widgets[entry_key] = tk.Entry(parent, width=UIConstants.ENTRY_WIDTH["standard"])
            self.entry_widgets[entry_key].grid(row=row, column=i*2+1, 
                                              padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
            self.entry_widgets[entry_key].insert(0, str(val))
    
    def create_task_points_tab(self, notebook):
        """Create task points configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="任务点")
        
        # Title
        self._create_title_label(frame, "任务点配置")
        
        # Point A
        self._create_title_label(frame, "点 A（取件）：", row=1, font_type="section")
        
        point_a_raw = self._get_config_value('task_points', 'point_A', 'position', default=[1.0, 0.5, 0.8])
        point_a = self._as_float_vector(point_a_raw, 3, 0.0)
        self._create_horizontal_vector_input(frame, 2, "点 A", "point_a", point_a)
        
        # Point B
        self._create_title_label(frame, "点 B（放置）：", row=3, font_type="section")
        
        point_b_raw = self._get_config_value('task_points', 'point_B', 'position', default=[3.0, 0.5, 0.8])
        point_b = self._as_float_vector(point_b_raw, 3, 0.0)
        self._create_horizontal_vector_input(frame, 4, "点 B", "point_b", point_b)
    
    def create_transport_object_tab(self, notebook):
        """Create transport object configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="运输物体")
        
        # Title
        self._create_title_label(frame, "运输物体配置")
        
        # Initial position
        obj_pos_raw = self._get_config_value('transport_object', 'initial_position', default=[1.0, 0.5, 0.5])
        obj_pos = self._as_float_vector(obj_pos_raw, 3, 0.0)
        self._create_vector_input(frame, 1, "初始位置：", "object.position", obj_pos)
        
        # Dimensions
        obj_dims = self._get_config_value('transport_object', 'dimensions', default={}) or {}
        obj_dims.setdefault('width', 0.1)
        obj_dims.setdefault('height', 0.1)
        obj_dims.setdefault('depth', 0.1)
        self._create_dimension_inputs(frame, 4, "object.dimensions", obj_dims, 
                                     ['width', 'height', 'depth'])
        
        # Mass
        mass = self._get_config_value('transport_object', 'mass', default=0.5)
        tk.Label(frame, text="质量（kg）：").grid(row=7, column=0, sticky="e", 
                                               padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.entry_widgets['object.mass'] = tk.Entry(frame, width=UIConstants.ENTRY_WIDTH["standard"])
        self.entry_widgets['object.mass'].grid(row=7, column=2, 
                                              padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.entry_widgets['object.mass'].insert(0, str(mass))
    
    def create_simulation_tab(self, notebook):
        """Create simulation configuration tab"""
        frame = ttk.Frame(notebook)
        notebook.add(frame, text="仿真")
        
        # Title
        self._create_title_label(frame, "仿真配置")
        
        # Timestep
        timestep = self._get_config_value('simulation', 'timestep', default=0.01) or 0.01
        tk.Label(frame, text="时间步长：").grid(row=1, column=0, sticky="e", 
                                              padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.entry_widgets['simulation.timestep'] = tk.Entry(frame, width=UIConstants.ENTRY_WIDTH["standard"])
        self.entry_widgets['simulation.timestep'].grid(row=1, column=1, 
                                                      padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.entry_widgets['simulation.timestep'].insert(0, str(timestep))
        
        # Gravity
        gravity_raw = self._get_config_value('simulation', 'gravity', default=[0.0, 0.0, -9.81])
        gravity = self._as_float_vector(gravity_raw, 3, 0.0)
        self._create_vector_input(frame, 2, "重力：", "simulation.gravity", gravity)
        
        # Real-time mode
        real_time = bool(self._get_config_value('simulation', 'real_time', default=False))
        tk.Label(frame, text="实时模式：").grid(row=5, column=0, sticky="e", 
                                                    padx=UIConstants.PADDING["small"], pady=UIConstants.PADDING["small"])
        self.real_time_var.set(real_time)
        tk.Checkbutton(frame, variable=self.real_time_var).grid(row=5, column=1, 
                                                               padx=UIConstants.PADDING["small"], 
                                                               pady=UIConstants.PADDING["small"], sticky="w")
    
    def _get_vector_from_widgets(self, key_prefix: str) -> List[float]:
        """Get vector values from widgets"""
        return [
            float(self.entry_widgets[f'{key_prefix}.x'].get()),
            float(self.entry_widgets[f'{key_prefix}.y'].get()),
            float(self.entry_widgets[f'{key_prefix}.z'].get())
        ]
    
    def _get_vector_custom_from_widgets(self, key_prefix: str, labels: List[str]) -> List[float]:
        """Get vector values from widgets with custom labels"""
        return [float(self.entry_widgets[f'{key_prefix}.{label}'].get()) for label in labels]
    
    def _ensure_nested_dict(self, *keys) -> None:
        """Ensure nested dictionary structure exists"""
        current = self.config_data
        for key in keys:
            if key not in current:
                current[key] = {}
            current = current[key]
    
    def get_values_from_widgets(self) -> Dict[str, Any]:
        """Get values from all entry widgets and update config_data"""
        try:
            # Ensure all necessary nested structures exist
            self._ensure_nested_dict('robot')
            self._ensure_nested_dict('wall', 'dimensions')
            self._ensure_nested_dict('hole', 'dimensions')
            self._ensure_nested_dict('task_points', 'point_A')
            self._ensure_nested_dict('task_points', 'point_B')
            self._ensure_nested_dict('transport_object', 'dimensions')
            self._ensure_nested_dict('simulation')

            # 优先：从 AssemblyConfigGUI 读取机器人相关配置（如果该页面存在）
            try:
                ag = getattr(self, 'assembly_gui', None)
                if ag is not None:
                    # 模型路径
                    if getattr(ag, 'robot_model_path_var', None) is not None:
                        model_path_val = (ag.robot_model_path_var.get() or "").strip()
                        if model_path_val:
                            self.config_data['robot']['model_path'] = model_path_val
                    # 基座位置
                    if all(getattr(ag, attr, None) is not None for attr in ('base_pos_x', 'base_pos_y', 'base_pos_z')):
                        self.config_data['robot']['base_position'] = [
                            float(ag.base_pos_x.get()),
                            float(ag.base_pos_y.get()),
                            float(ag.base_pos_z.get()),
                        ]
                    # 基座姿态（RPY）
                    if all(getattr(ag, attr, None) is not None for attr in ('base_r', 'base_p', 'base_y')):
                        self.config_data['robot']['base_orientation'] = [
                            float(ag.base_r.get()),
                            float(ag.base_p.get()),
                            float(ag.base_y.get()),
                        ]
            except Exception:
                # 读取装配页失败不应阻断整体保存/应用流程，交由下方通用控件逻辑兜底
                pass

            # Robot configuration（兜底：仅当传统控件存在时才读取）
            if 'robot.model_path' in self.entry_widgets:
                self.config_data['robot']['model_path'] = self.entry_widgets['robot.model_path'].get()
            base_pos_keys = [f'robot.base_position.{k}' for k in ('x', 'y', 'z')]
            if all(k in self.entry_widgets for k in base_pos_keys):
                self.config_data['robot']['base_position'] = self._get_vector_from_widgets('robot.base_position')
            base_ori_keys = [f'robot.base_orientation.{k}' for k in ('roll', 'pitch', 'yaw')]
            if all(k in self.entry_widgets for k in base_ori_keys):
                self.config_data['robot']['base_orientation'] = self._get_vector_custom_from_widgets(
                    'robot.base_orientation', ['roll', 'pitch', 'yaw'])

            # Wall configuration
            self.config_data['wall']['position'] = self._get_vector_from_widgets('wall.position')
            for dim in ['width', 'height', 'thickness']:
                self.config_data['wall']['dimensions'][dim] = float(
                    self.entry_widgets[f'wall.dimensions.{dim}'].get())

            # Hole configuration
            self.config_data['hole']['position_relative_to_wall'] = self._get_vector_from_widgets('hole.position')
            for dim in ['width', 'height']:
                self.config_data['hole']['dimensions'][dim] = float(
                    self.entry_widgets[f'hole.dimensions.{dim}'].get())

            # Task points
            self.config_data['task_points']['point_A']['position'] = self._get_vector_from_widgets('point_a')
            self.config_data['task_points']['point_B']['position'] = self._get_vector_from_widgets('point_b')

            # Transport object
            self.config_data['transport_object']['initial_position'] = self._get_vector_from_widgets('object.position')
            for dim in ['width', 'height', 'depth']:
                self.config_data['transport_object']['dimensions'][dim] = float(
                    self.entry_widgets[f'object.dimensions.{dim}'].get())
            self.config_data['transport_object']['mass'] = float(self.entry_widgets['object.mass'].get())

            # Simulation
            self.config_data['simulation']['timestep'] = float(self.entry_widgets['simulation.timestep'].get())
            self.config_data['simulation']['gravity'] = self._get_vector_from_widgets('simulation.gravity')
            self.config_data['simulation']['real_time'] = self.real_time_var.get()

            return self.config_data
        except (ValueError, KeyError) as e:
            # Allow UI to handle the error display
            raise ValueError(f"Invalid input or configuration structure: {e}")
    
    def apply_changes(self):
        """Apply configuration changes"""
        try:
            config = self.get_values_from_widgets()
        except Exception as e:
            ErrorHandler.show_error("应用失败", f"应用配置失败：\n{e}")
            return
        if self.on_apply_callback:
            try:
                self.on_apply_callback(config)
            except Exception as e:
                ErrorHandler.show_error("回调执行失败", f"应用回调出错：\n{e}")
    
    def save_changes(self):
        """Save configuration changes to file"""
        try:
            self.config_data = self.get_values_from_widgets()
            self.save_config()
            ErrorHandler.show_info("已保存", f"配置已保存至\n{self.config_path}")
        except Exception as e:
            ErrorHandler.show_error("保存失败", f"保存配置失败：\n{e}")
    
    def reset_values(self):
        """Reset values to original configuration"""
        self.load_config()
        # Refresh window
        if self.window:
            self.window.destroy()
            self.show()