import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext, filedialog
import pybullet as p
import pybullet_data
import threading
import time
import numpy as np
import traceback
from typing import Dict, Any
import sys
import os
import json
import csv

# Add parent directory to path for imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from src.config_loader import ConfigLoader
from src.robot.arm_controller import create_arm_controller
from src.simulation.environment import Environment
from src.gui.config_window import ConfigWindow
from src.planning.ai_rrt_star import AIRRTStarPlanner
from src.planning.collision_checker import CollisionChecker
from src.planning.path_optimizer import PathOptimizer
from src.planning.path_executor import PathExecutor
from src.simulation.recording import SimulationRecorder
from src.simulation.playback import SimulationPlayer
from src.gui.joint_controls import SimController, JointControls
from src.gui.ui_utils import UIConstants, UIBuilder, ErrorHandler, FileDialogHelper

# 路径执行参数
PATH_EXECUTION_STEPS = 30  # 每个路径点的仿真步数（增加以提高精度）
PATH_EXECUTION_DELAY = 0.03  # 每个路径点的延时（秒）
KEYPOINT_PAUSE_TIME = 1.0  # 关键点停留时间（秒）
PATH_COLOR = [0.2, 0.5, 0.2]  # 路径颜色（暗绿色）
# 新增：路径点可视化样式
PATH_POINT_RADIUS = 0.01
PATH_POINT_ALPHA = 0.8
PATH_POINT_STEP = 5  # 每隔多少个点渲染一个标记点，数值越大越稀疏
# 文本标注样式（用于P1..PN）
PATH_TEXT_SIZE = 1.2
PATH_TEXT_Z_OFFSET = 0.02

TASK_MARKER_RADIUS = 0.05  # 任务标记球体半径（米）
OBJECT_ATTACHMENT_OFFSET = 0.05  # 物体附着时的偏移量（米）- 物体在末端下方5cm


class MainWindow:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("机械臂仿真 - 可行性测试")
        
        # Get window dimensions from config or use defaults
        self._setup_window_geometry()
        
        # Simulation components
        self.physics_client = None
        self.config_loader = None
        self.arm_controller = None
        self.environment = None
        self.config_window = None
        
        # Path planning components
        self.path_planner = None
        self.collision_checker = None
        self.path_optimizer = None
        self.path_executor = None

        # Recording and playback components
        self.recorder = SimulationRecorder()
        self.player = SimulationPlayer()
        # 导入/导出缓存
        self.last_optimized_path = None
        self.last_task_points = None

        # Simulation state
        self.simulation_running = False
        self.simulation_thread = None

        # Drag-EEF control state
        self.drag_mode = False
        self.mouse_dragging = False
        self.drag_plane_z = 0.0
        self.gizmo_visual = None
        self.gizmo_id = None

        # Joint control UI state
        self.joint_frame = None
        self.joint_sliders = []
        self.joint_names = []
        self.last_joint_slider_time = 0.0

        # Controllers (thin delegation to decouple responsibilities)
        self.sim_controller = SimController(self)
        self.joint_controller = JointControls(self)
        
        # 碰撞检测优化：实时状态管理
        self.last_collision_check_time = 0
        self.collision_check_interval = 0.05  # 50ms间隔，提高实时性
        self.current_collision_pairs = set()  # 当前碰撞对
        self.last_collision_pairs = set()     # 上次碰撞对
        self.collision_highlight_active = False  # 碰撞高亮状态
        
        # 可视化相关
        self.path_visualization = []
        self.point_markers = []
        self.debug_text_items = []
        self.original_colors = {}
        
        # Create GUI
        self._create_control_panel()
        self._create_log_panel()
        self._create_bottom_panel()
        
        # Initialize simulation
        self.initialize_simulation()
        
    def _setup_window_geometry(self):
        """Setup window geometry from defaults"""
        self.root.geometry(UIConstants.DEFAULT_WINDOW_SIZE)
    
    def _create_control_panel(self):
        """Create control panel on the left side"""
        # Create main frame
        self.main_frame = tk.Frame(self.root)
        self.main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # Left panel - Control panel (moved to the right side to leave left side for logs)
        left_panel = tk.Frame(self.main_frame, width=320)
        left_panel.pack(side=tk.RIGHT, fill=tk.Y, padx=(10, 0))
        
        # Title
        title_label = tk.Label(left_panel, text="控制面板", 
                              font=("Arial", 14, "bold"))
        title_label.pack(pady=(0, 10))
        
        # Configuration section
        config_frame = tk.LabelFrame(left_panel, text="配置", padx=10, pady=10)
        config_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.config_btn = tk.Button(config_frame, text="打开配置管理器",
                                   command=self.open_config_window,
                                   bg="#2196F3", fg="white", padx=10, pady=5)
        self.config_btn.pack(fill=tk.X)
        
        self.reload_btn = tk.Button(config_frame, text="重新加载配置",
                                   command=self.reload_configuration,
                                   padx=10, pady=5)
        self.reload_btn.pack(fill=tk.X, pady=(5, 0))
        
        # Simulation control section
        control_frame = tk.LabelFrame(left_panel, text="仿真控制", padx=10, pady=10)
        control_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.start_btn = tk.Button(control_frame, text="开始仿真",
                                  command=self.start_simulation,
                                  bg="#4CAF50", fg="white", padx=10, pady=5)
        self.start_btn.pack(fill=tk.X)
        
        self.pause_btn = tk.Button(control_frame, text="暂停仿真",
                                  command=self.pause_simulation,
                                  state=tk.DISABLED, padx=10, pady=5)
        self.pause_btn.pack(fill=tk.X, pady=(5, 0))
        
        self.reset_btn = tk.Button(control_frame, text="重置环境",
                                  command=self.reset_environment,
                                  bg="#FF9800", fg="white", padx=10, pady=5)
        self.reset_btn.pack(fill=tk.X, pady=(5, 0))

        # Joint control moved under log panel; will be created in _create_log_panel
        self.joint_frame = None
        
        # Reachability test section
        test_frame = tk.LabelFrame(left_panel, text="可达性测试", padx=10, pady=10)
        test_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.test_btn = tk.Button(test_frame, text="测试可达性",
                                command=self.test_reachability,
                                bg="#9C27B0", fg="white", padx=10, pady=5)
        self.test_btn.pack(fill=tk.X)
        
        tk.Label(test_frame, text="检查 A 与 B 点是否可达",
                font=("Arial", 9)).pack(pady=(5, 0))
        
        # Path planning section
        planning_frame = tk.LabelFrame(left_panel, text="路径规划", padx=10, pady=10)
        planning_frame.pack(fill=tk.X, pady=(0, 10))

        self.execute_btn = UIBuilder.create_button(
            planning_frame, "执行三阶段任务", 
            command=self.execute_three_stages, color_type="primary"
        )
        self.execute_btn.pack(fill=tk.X)

        tk.Label(planning_frame, text="执行三段式路径：当前→物体→A→B",
                font=("Arial", 9)).pack(pady=(5, 0))

        # Recording and Playback section
        recording_frame = tk.LabelFrame(left_panel, text="数据导入与导出", padx=10, pady=10)
        recording_frame.pack(fill=tk.X, pady=(0, 10))

        # Recording controls
        recording_controls = tk.Frame(recording_frame)
        recording_controls.pack(fill=tk.X, pady=(0, 5))

        self.record_btn = tk.Button(recording_controls, text="导出数据",
                                   command=self.export_data,
                                   bg="#E91E63", fg="white", padx=10, pady=5)
        self.record_btn.pack(fill=tk.X)

        # Playback controls
        playback_controls = tk.Frame(recording_frame)
        playback_controls.pack(fill=tk.X, pady=(5, 0))

        self.load_btn = tk.Button(playback_controls, text="导入数据",
                                 command=self.import_data,
                                 padx=10, pady=5)
        self.load_btn.pack(fill=tk.X, pady=(0, 2))

        playback_buttons = tk.Frame(playback_controls)
        playback_buttons.pack(fill=tk.X)

        self.play_btn = tk.Button(playback_buttons, text="播放",
                                 command=self.play_recording,
                                 state=tk.DISABLED, width=8)
        self.play_btn.pack(side=tk.LEFT, padx=(0, 2), fill=tk.X, expand=True)

        self.pause_play_btn = tk.Button(playback_buttons, text="暂停",
                                       command=self.pause_recording,
                                       state=tk.DISABLED, width=8)
        self.pause_play_btn.pack(side=tk.LEFT, padx=(2, 0), fill=tk.X, expand=True)

        # Status section
        status_frame = tk.LabelFrame(left_panel, text="状态", padx=10, pady=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))
        
        # Robot status
        UIBuilder.create_label(status_frame, "机器人：", row=0, column=0, font_type="section")
        self.robot_status = tk.Label(status_frame, text="未加载", fg="red")
        self.robot_status.grid(row=0, column=1, sticky="w", padx=(5, 0))
        
        # Environment status
        UIBuilder.create_label(status_frame, "环境：", row=1, column=0, font_type="section")
        self.env_status = tk.Label(status_frame, text="未加载", fg="red")
        self.env_status.grid(row=1, column=1, sticky="w", padx=(5, 0))
        
        # Simulation status
        UIBuilder.create_label(status_frame, "仿真：", row=2, column=0, font_type="section")
        self.sim_status = tk.Label(status_frame, text="已停止", fg="orange")
        self.sim_status.grid(row=2, column=1, sticky="w", padx=(5, 0))
        
    
    def _create_log_panel(self):
        """Create log panel with copyable text"""
        from tkinter import scrolledtext
        
        # Right panel - Log display
        right_panel = tk.Frame(self.main_frame)
        right_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        # Log display frame
        log_label = tk.Label(right_panel, text="系统日志", font=("Arial", 12, "bold"))
        log_label.pack(pady=(0, 5))
        
        # Scrollable text widget for logs (can select and copy)
        self.log_text = scrolledtext.ScrolledText(right_panel, height=18, wrap=tk.WORD)
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Make it read-only initially but still selectable
        self.log_text.config(state=tk.DISABLED)

        # Joint control section under the log panel
        self.joint_frame = tk.LabelFrame(right_panel, text="关节控制", padx=10, pady=10)
        self.joint_frame.pack(fill=tk.BOTH, expand=False, padx=5, pady=(5, 10))
        tk.Label(self.joint_frame, text="机器人未加载，初始化后显示关节滑块", font=("Arial", 9)).pack(fill=tk.X)
        
        # Attach joint controller to the created frame
        if hasattr(self, 'joint_controller') and self.joint_controller:
            self.joint_controller.attach_to_frame(self.joint_frame)
        
    def _create_bottom_panel(self):
        """Create bottom panel with viewer info and exit button"""
        bottom_frame = tk.Frame(self.root)
        bottom_frame.pack(fill=tk.X, padx=10, pady=(0, 10))
        
        tk.Label(bottom_frame, text="三维查看器：", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=(0, 5))
        tk.Label(bottom_frame, text="使用外部物理仿真 GUI 窗口进行三维可视化", 
                fg="gray").pack(side=tk.LEFT)
        
        # Exit button
        exit_btn = tk.Button(bottom_frame, text="退出", command=self.on_closing,
                           bg="#f44336", fg="white", padx=20)
        exit_btn.pack(side=tk.RIGHT)
    
    def initialize_simulation(self):
        """Initialize PyBullet simulation"""
        try:
            # Connect to PyBullet in GUI mode
            self.physics_client = p.connect(p.GUI)
            p.setAdditionalSearchPath(pybullet_data.getDataPath())
            
            # Configure visualization - show only render view (hide side panels and previews)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)                       # 隐藏GUI面板
            p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)        # 关闭RGB预览
            p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)      # 关闭Depth预览
            p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0) # 关闭分割预览
            p.configureDebugVisualizer(p.COV_ENABLE_SINGLE_STEP_RENDERING, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_TINY_RENDERER, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_WIREFRAME, 0)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)                   # 可按需切换阴影
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
            
            # Set camera from config or defaults
            self._reset_camera_view()
            
            # Load configuration
            self.config_loader = ConfigLoader()
            
            # Setup environment
            self.environment = Environment(self.config_loader, self.physics_client)
            self.environment.setup_environment()
            self.env_status.config(text="已加载", fg="green")
            
            # Initialize arm controller
            self.arm_controller = create_arm_controller(self.config_loader, self.physics_client)
            self.robot_status.config(text="已加载", fg="green")

            # Build and sync joint sliders
            self.joint_controller.build_joint_sliders()
            self.joint_controller.sync_joint_sliders_from_robot()
            
            # Initialize path planning components
            self._initialize_planning_components()
            
            self.update_status("系统就绪")
            
        except Exception as e:
            self.update_status(f"初始化路径规划组件失败: {e}")
            ErrorHandler.show_error("初始化错误", f"仿真初始化失败：\n{e}")
    
    def open_config_window(self):
        """Open configuration management window"""
        if not self.config_window:
            self.config_window = ConfigWindow(
                self.root, 
                on_apply_callback=self.on_config_applied
            )
        self.config_window.show()
    
    def on_config_applied(self, new_config: Dict[str, Any]):
        """Handle configuration changes from config window"""
        self.update_status("正在应用配置...")
        
        try:
            # 使用完全重置方案避免重复删除问题
            if hasattr(self, 'physics_client'):
                # 清除所有可视化元素
                self._clear_visualizations()
                
                # 重置仿真状态（这会清除所有物体，避免重复删除）
                p.resetSimulation(physicsClientId=self.physics_client)
                
                # 重新设置物理参数
                p.setGravity(0, 0, -9.81, physicsClientId=self.physics_client)
                p.setTimeStep(0.01, physicsClientId=self.physics_client)
            
            # Create new ConfigLoader with updated configuration
            self.config_loader = ConfigLoader()
            # Update the config loader's internal config directly
            self.config_loader._config = new_config
            
            # Recreate environment (不需要cleanup，因为resetSimulation已经清除了所有物体)
            self.environment = Environment(self.config_loader, self.physics_client)
            self.environment.setup_environment()
            
            # Recreate arm controller (不需要手动删除机器人，因为resetSimulation已经清除)
            self.arm_controller = create_arm_controller(self.config_loader, self.physics_client)
            
            # Reinitialize path planning components with new arm controller
            self._initialize_planning_components()

            # Rebuild and sync joint sliders
            self.joint_controller.build_joint_sliders()
            self.joint_controller.sync_joint_sliders_from_robot()

            self.update_status("配置已应用")
            
        except Exception as e:
            self.update_status(f"配置错误: {e}")
            ErrorHandler.show_error("配置错误", f"应用配置失败:\n{e}")
    
    def reload_configuration(self):
        """Reload configuration from file"""
        try:
            self.config_loader = ConfigLoader()
            self.on_config_applied(self.config_loader.get_full_config())
            self.update_status("配置已重新加载")
        except Exception as e:
            self.update_status(f"重新加载失败: {e}")
    
    def start_simulation(self):
        """Start simulation loop (delegated)"""
        return self.sim_controller.start_simulation()
    
    def pause_simulation(self):
        """Pause simulation loop (delegated)"""
        return self.sim_controller.pause_simulation()
    
    def simulation_loop(self):
        """Main simulation loop (delegated)"""
        return self.sim_controller.simulation_loop()
    
    def reset_environment(self):
        """Reset environment to initial state (delegated)"""
        return self.sim_controller.reset_environment()
    
    # -------------------- 关节控制（滑块） - 委托给 joint_controller --------------------
    # 这些方法已经移除，直接使用 self.joint_controller 的方法


    def test_reachability(self):
        """Test reachability of task points"""
        self.update_status("正在测试可达性...")

        try:
            # Get task points
            task_points = self.config_loader.get_task_points()
            point_a = task_points['point_A']['position']
            point_b = task_points['point_B']['position']

            # Get transport object position
            transport_object = self.config_loader.get_transport_object_config()
            object_position = transport_object['initial_position']

            # Perform reachability check - now testing three points
            self._check_reachability(object_position, point_a, point_b)

        except Exception as e:
            error_msg = f"可达性测试失败: {str(e)}"
            self.update_status(error_msg)
            print(f"ERROR: {error_msg}")
            print("完整堆栈：")
            traceback.print_exc()
    
    def _check_reachability(self, object_position, point_a, point_b):
        """Check if points are reachable by the robot using KDL kinematics"""
        try:
            # Use ArmController's precise reachability checking with KDL
            # This will call KDL inverse kinematics and expose any problems
            object_reachable = self.arm_controller.check_workspace_reachability(object_position)
            a_reachable = self.arm_controller.check_workspace_reachability(point_a)
            b_reachable = self.arm_controller.check_workspace_reachability(point_b)

            # 获取详细结果
            results = []
            if object_reachable:
                results.append("物体：可达")
            else:
                results.append("物体：不可达")

            if a_reachable:
                results.append("A点：可达")
            else:
                results.append("A点：不可达")

            if b_reachable:
                results.append("B点：可达")
            else:
                results.append("B点：不可达")

            # Update status based on results
            if object_reachable and a_reachable and b_reachable:
                self.update_status("三个点均可达")
            else:
                self.update_status(f"可达性：{', '.join(results)}")

        except Exception as e:
            error_msg = f"可达性检查失败: {str(e)}"
            self.update_status(error_msg)
            print(f"ERROR in _check_reachability: {error_msg}")
            print("完整堆栈：")
            traceback.print_exc()
    
    def _calculate_distance(self, point):
        """Calculate Euclidean distance from origin"""
        return (point[0]**2 + point[1]**2 + point[2]**2) ** 0.5
    
    def _initialize_planning_components(self):
        """Initialize path planning components"""
        try:
            self.collision_checker = CollisionChecker(
                self.arm_controller, 
                self.environment, 
                self.config_loader
            )
            self.path_planner = AIRRTStarPlanner(
                self.arm_controller, 
                self.environment, 
                self.config_loader,
                self.collision_checker  # Pass the shared collision checker
            )
            self.path_optimizer = PathOptimizer(
                self.arm_controller,
                self.config_loader
            )
            self.path_executor = PathExecutor(
                self.arm_controller,
                self.config_loader
            )
            self.update_status("路径规划组件已初始化")
        except Exception as e:
            self.update_status(f"初始化路径规划组件失败: {e}")
    
    def _print_debug_coordinates(self, stage_name):
        """打印KDL、PyBullet和真实机械臂末端坐标"""
        print(f"\n=== {stage_name} 末端坐标调试信息 ===")

        # 获取当前关节角度
        current_joints = self.arm_controller.get_current_joint_positions()
        print(f"当前关节角度: {[f'{j:.4f}' for j in current_joints]}")

        # KDL正运动学计算
        kdl_result = self.arm_controller.forward_kinematics(current_joints)
        kdl_position = kdl_result[0] if kdl_result else [0, 0, 0]
        print(f"KDL计算末端坐标: [{kdl_position[0]:.4f}, {kdl_position[1]:.4f}, {kdl_position[2]:.4f}]")

        # PyBullet仿真中的实际末端坐标
        end_link_state = p.getLinkState(self.arm_controller.robot_loader.robot_id,
                                       self.arm_controller.robot_loader.end_effector_index,
                                       physicsClientId=self.arm_controller.physics_client)
        pybullet_position = list(end_link_state[0])
        print(f"PyBullet末端坐标: [{pybullet_position[0]:.4f}, {pybullet_position[1]:.4f}, {pybullet_position[2]:.4f}]")

        # 真实机械臂末端坐标（与PyBullet相同，因为这是仿真环境）
        print(f"真实机械臂末端坐标: [{pybullet_position[0]:.4f}, {pybullet_position[1]:.4f}, {pybullet_position[2]:.4f}]")

        # 计算误差（如果可能的话）
        try:
            if hasattr(kdl_position, '__len__') and len(kdl_position) >= 3:
                kdl_error = ((kdl_position[0] - pybullet_position[0])**2 +
                            (kdl_position[1] - pybullet_position[1])**2 +
                            (kdl_position[2] - pybullet_position[2])**2)**0.5
                print(f"KDL与PyBullet误差: {kdl_error:.6f}m")
            else:
                print("无法计算误差：KDL返回格式不匹配")
        except Exception as e:
            print(f"误差计算失败: {e}")
        print("=" * 50)

    def execute_three_stages(self):
        """执行完整路径：当前位置→物体→A点→B点"""
        self.update_status("开始执行完整路径...")

        # 暂停仿真以避免规划期间的副作用
        was_running = self.simulation_running
        if was_running:
            self.pause_simulation()

        try:
            # 获取配置中的任务点和物体位置
            task_points = self.config_loader.get_task_points()
            point_a = task_points['point_A']['position']
            point_b = task_points['point_B']['position']
            transport_object_config = self.config_loader.get_full_config()['transport_object']
            object_position = transport_object_config['initial_position']

            # 获取位置容差配置
            position_tolerance = self.config_loader.get_full_config()['path_planning']['execution']['position_tolerance']

            # 清除旧的可视化
            self._clear_visualizations()

            self.update_status("规划完整路径：当前 → 物体 → A → B...")

            # 保存当前机器人状态
            saved_joint_positions = self.arm_controller.get_current_joint_positions()

            # 计算各点的逆运动学
            config_object = self.arm_controller.inverse_kinematics(object_position, seed_angles=saved_joint_positions)
            if config_object is None:
                raise RuntimeError("无法求解物体位置的关节配置")

            config_a = self.arm_controller.inverse_kinematics(point_a, seed_angles=config_object)
            if config_a is None:
                raise RuntimeError("无法求解点A的关节配置")

            config_b = self.arm_controller.inverse_kinematics(point_b, seed_angles=config_a)
            if config_b is None:
                raise RuntimeError("无法求解点B的关节配置")

            # 立即恢复机器人状态
            self.arm_controller.set_joint_positions(saved_joint_positions)

            # 规划完整路径（忽略物体碰撞，因为要抓取它）
            self.collision_checker.ignore_transport_object = True

            # 分段规划然后合并（允许部分路径失败）
            try:
                path1 = self.path_planner.plan_auto(saved_joint_positions, config_object)
            except Exception as e:
                self.update_status(f"警告：无法规划到物体的路径: {e}")
                # 检查碰撞对
                has_collision, collision_pairs = self.collision_checker.check_collision_detailed(config_object)
                if has_collision and collision_pairs:
                    self._visualize_collision_points(collision_pairs)
                path1 = [saved_joint_positions, config_object]  # 直接尝试移动

            try:
                path2 = self.path_planner.plan_auto(config_object, config_a)
            except Exception as e:
                self.update_status(f"警告：无法规划到点A的路径: {e}")
                # 检查碰撞对
                has_collision, collision_pairs = self.collision_checker.check_collision_detailed(config_a)
                if has_collision and collision_pairs:
                    self._visualize_collision_points(collision_pairs)
                path2 = [config_object, config_a]  # 直接尝试移动

            try:
                path3 = self.path_planner.plan_auto(config_a, config_b)
            except Exception as e:
                self.update_status(f"警告：无法规划到点B的路径: {e}")
                # 检查碰撞对
                has_collision, collision_pairs = self.collision_checker.check_collision_detailed(config_b)
                if has_collision and collision_pairs:
                    self._visualize_collision_points(collision_pairs)
                path3 = [config_a, config_b]  # 直接尝试移动

            # 合并路径（去除重复点）
            full_path = path1[:-1] + path2[:-1] + path3

            # 优化完整路径
            optimized_path = self.path_optimizer.optimize_path(full_path, self.collision_checker)
            # 缓存供导出使用
            self.last_optimized_path = optimized_path
            self.last_task_points = {
                'object': object_position,
                'point_A': point_a,
                'point_B': point_b
            }

            # 可视化完整路径
            self._visualize_path_segment(optimized_path, PATH_COLOR, "完整路径")

            # 记录规划路径到录制数据（如果正在录制）
            if self.recorder.is_recording:
                self.recorder.record_planned_path(optimized_path)

            # 添加任务点标记
            self._add_point_markers(object_position, point_a, point_b)

            # 执行完整路径
            self.update_status("开始执行完整路径...")

            # 记录关键点在路径中的位置
            object_idx = None
            a_idx = None

            # 找到最接近物体和A点的路径索引
            for i, config in enumerate(optimized_path):
                pos, _ = self.arm_controller.forward_kinematics(config)

                # 检查是否接近物体位置
                if object_idx is None:
                    dist_to_object = ((pos[0] - object_position[0])**2 +
                                    (pos[1] - object_position[1])**2 +
                                    (pos[2] - object_position[2])**2)**0.5
                    if dist_to_object < position_tolerance:
                        object_idx = i

                # 检查是否接近A点
                if a_idx is None:
                    dist_to_a = ((pos[0] - point_a[0])**2 +
                               (pos[1] - point_a[1])**2 +
                               (pos[2] - point_a[2])**2)**0.5
                    if dist_to_a < position_tolerance:
                        a_idx = i

            # 执行路径，在关键点停留
            object_attached = False  # 标记物体是否已吸附
            for i, config in enumerate(optimized_path):
                # 直接尝试移动，物理引擎会自动处理碰撞
                self.arm_controller.set_joint_positions(config)

                # 执行仿真步进
                for _ in range(PATH_EXECUTION_STEPS):
                    p.stepSimulation(physicsClientId=self.arm_controller.physics_client)

                    # 如果物体已吸附，让它跟随末端执行器
                    if object_attached and self.environment.transport_object_id is not None:
                        # 获取末端执行器位置
                        end_effector_state = p.getLinkState(
                            self.arm_controller.robot_loader.robot_id,
                            self.arm_controller.robot_loader.end_effector_index,
                            physicsClientId=self.physics_client
                        )
                        # 更新物体位置（稍微偏移以模拟抓取）
                        object_pos = list(end_effector_state[0])
                        object_pos[2] -= OBJECT_ATTACHMENT_OFFSET
                        p.resetBasePositionAndOrientation(
                            self.environment.transport_object_id,
                            object_pos,
                            [0, 0, 0, 1],
                            physicsClientId=self.physics_client
                        )

                time.sleep(PATH_EXECUTION_DELAY)

                # 记录当前帧数据（如果正在录制）
                self._integrate_recording_into_execution()

                # 在物体位置停留并"吸附"
                if i == object_idx and not object_attached:
                    try:
                        cur_pos, _ = self.arm_controller.forward_kinematics(config)
                        err = ((cur_pos[0] - object_position[0])**2 +
                               (cur_pos[1] - object_position[1])**2 +
                               (cur_pos[2] - object_position[2])**2) ** 0.5
                        self.update_status(f"到达物体点，位置误差：{err*100:.1f}cm")
                        self.update_status(f"目标(物体)：[{object_position[0]:.3f}, {object_position[1]:.3f}, {object_position[2]:.3f}]")
                        self.update_status(f"实际到达：[{cur_pos[0]:.3f}, {cur_pos[1]:.3f}, {cur_pos[2]:.3f}]")
                    except Exception:
                        pass
                    self.update_status("已到达物体，开始吸附...")
                    object_attached = True
                    time.sleep(KEYPOINT_PAUSE_TIME)

                # 在A点停留
                elif i == a_idx:
                    try:
                        cur_pos, _ = self.arm_controller.forward_kinematics(config)
                        err = ((cur_pos[0] - point_a[0])**2 +
                               (cur_pos[1] - point_a[1])**2 +
                               (cur_pos[2] - point_a[2])**2) ** 0.5
                        self.update_status(f"到达 A 点，位置误差：{err*100:.1f}cm")
                        self.update_status(f"A 点目标：[{point_a[0]:.3f}, {point_a[1]:.3f}, {point_a[2]:.3f}]")
                        self.update_status(f"实际到达：[{cur_pos[0]:.3f}, {cur_pos[1]:.3f}, {cur_pos[2]:.3f}]")
                    except Exception:
                        pass
                    self.update_status("已携带物体到达 A 点...")
                    time.sleep(KEYPOINT_PAUSE_TIME)

                # 在B点（最后）释放
                elif i == len(optimized_path) - 1:
                    try:
                        cur_pos, _ = self.arm_controller.forward_kinematics(config)
                        err = ((cur_pos[0] - point_b[0])**2 +
                               (cur_pos[1] - point_b[1])**2 +
                               (cur_pos[2] - point_b[2])**2) ** 0.5
                        self.update_status(f"到达 B 点，位置误差：{err*100:.1f}cm")
                        self.update_status(f"B 点目标：[{point_b[0]:.3f}, {point_b[1]:.3f}, {point_b[2]:.3f}]")
                        self.update_status(f"实际到达：[{cur_pos[0]:.3f}, {cur_pos[1]:.3f}, {cur_pos[2]:.3f}]")
                    except Exception:
                        pass
                    self.update_status("已到达 B 点，释放物体...")
                    object_attached = False
                    # 将物体放置在B点位置
                    if self.environment.transport_object_id is not None:
                        p.resetBasePositionAndOrientation(
                            self.environment.transport_object_id,
                            point_b,
                            [0, 0, 0, 1],
                            physicsClientId=self.physics_client
                        )
                    time.sleep(KEYPOINT_PAUSE_TIME)

            # 显示最终位置和误差
            final_joints = self.arm_controller.get_current_joint_positions()
            final_pos, _ = self.arm_controller.forward_kinematics(final_joints)

            # 计算误差
            error = ((final_pos[0] - point_b[0])**2 +
                    (final_pos[1] - point_b[1])**2 +
                    (final_pos[2] - point_b[2])**2)**0.5

            # 控制台输出
            print(f"\n=== 执行完成 ===")
            print(f"最终到达位置: [{final_pos[0]:.3f}, {final_pos[1]:.3f}, {final_pos[2]:.3f}]")
            print(f"目标B点位置: [{point_b[0]:.3f}, {point_b[1]:.3f}, {point_b[2]:.3f}]")
            print(f"执行误差: {error*100:.1f}cm")

            # GUI日志输出详细信息
            self.update_status(f"路径执行完成！最终误差：{error*100:.1f}cm")
            self.update_status(f"B 点目标：[{point_b[0]:.3f}, {point_b[1]:.3f}, {point_b[2]:.3f}]")
            self.update_status(f"实际到达：[{final_pos[0]:.3f}, {final_pos[1]:.3f}, {final_pos[2]:.3f}]")

            # 检查误差是否超过容差
            tolerance = self.config_loader.get_full_config()['path_planning']['execution']['position_tolerance']
            if error > tolerance:
                self.update_status(f"警告：误差 {error*100:.1f}cm 超出容差 {tolerance*100:.1f}cm")

        except Exception as e:
            self.update_status(f"执行错误: {str(e)}")
            print("Full traceback:")
            traceback.print_exc()
        finally:
            # 恢复碰撞检测
            self.collision_checker.ignore_transport_object = False
            # 恢复仿真运行状态
            if was_running:
                self.start_simulation()

    def _visualize_path_segment(self, path, color, label):
        """可视化单个路径段 - 使用简单的线段连接路径点，并为每个路径点添加标记小球"""
        if not hasattr(self, 'path_visualization'):
            self.path_visualization = []
        if not hasattr(self, 'point_markers'):
            self.point_markers = []

        # 直接使用路径点的末端位置来绘制，避免移动机械臂
        # 使用PyBullet IK来获取每个配置的末端位置
        positions = []

        for config in path:
            # 使用PyBullet的正向运动学计算末端位置
            # 通过IK的副作用获取末端位置，而不实际移动机械臂
            # 使用calculateInverseKinematics的restPoses参数来设置关节配置

            # 获取当前末端执行器的目标位置
            # 这里我们使用一个技巧：用IK求解当前配置对应的末端位置
            # 首先保存当前状态
            saved_states = []
            for j in range(len(config)):
                state = p.getJointState(
                    self.arm_controller.robot_loader.robot_id,
                    j,
                    physicsClientId=self.physics_client
                )
                saved_states.append(state[0])

            # 临时设置关节状态来计算末端位置
            for j, angle in enumerate(config):
                p.resetJointState(
                    self.arm_controller.robot_loader.robot_id,
                    j,
                    angle,
                    targetVelocity=0,
                    physicsClientId=self.physics_client
                )

            # 获取末端位置
            link_state = p.getLinkState(
                self.arm_controller.robot_loader.robot_id,
                self.arm_controller.robot_loader.end_effector_index,
                physicsClientId=self.physics_client
            )
            positions.append(list(link_state[0]))

            # 立即恢复原始状态
            for j, angle in enumerate(saved_states):
                p.resetJointState(
                    self.arm_controller.robot_loader.robot_id,
                    j,
                    angle,
                    targetVelocity=0,
                    physicsClientId=self.physics_client
                )

        # 绘制路径线段
        for i in range(len(positions) - 1):
            line_id = p.addUserDebugLine(
                positions[i],
                positions[i + 1],
                lineColorRGB=color,
                lineWidth=3,
                physicsClientId=self.physics_client
            )
            self.path_visualization.append(line_id)

        # 新增：为路径点添加小球标记
        try:
            rgba = [color[0], color[1], color[2], PATH_POINT_ALPHA]
            point_shape = p.createVisualShape(
                p.GEOM_SPHERE,
                radius=PATH_POINT_RADIUS,
                rgbaColor=rgba,
                physicsClientId=self.physics_client
            )
            for idx, pos in enumerate(positions):
                if idx % PATH_POINT_STEP != 0:
                    continue
                marker_id = p.createMultiBody(
                    baseVisualShapeIndex=point_shape,
                    basePosition=pos,
                    physicsClientId=self.physics_client
                )
                self.point_markers.append(marker_id)
        except Exception:
            pass

        # 新增：为每个路径点添加文本标注 P1..PN（按采样顺序连续编号）
        if not hasattr(self, 'debug_text_items'):
            self.debug_text_items = []
        try:
            label_idx = 0
            for idx, pos in enumerate(positions):
                if idx % PATH_POINT_STEP != 0:
                    continue
                pt_label = f"P{label_idx+1}"
                text_pos = [pos[0], pos[1], pos[2] + PATH_TEXT_Z_OFFSET]
                txt_id = p.addUserDebugText(
                    pt_label,
                    text_pos,
                    textColorRGB=color,
                    textSize=PATH_TEXT_SIZE,
                    physicsClientId=self.physics_client
                )
                self.debug_text_items.append(txt_id)
                label_idx += 1
        except Exception:
            pass

        self.update_status(f"已可视化{label}路径: {len(path)} 个路径点（含可视化点）")

        # 日志输出：路径采样点坐标
        try:
            sampled_points = []
            _label_idx = 0
            for idx, pos in enumerate(positions):
                if idx % PATH_POINT_STEP != 0:
                    continue
                sampled_points.append((_label_idx + 1, pos))
                _label_idx += 1
            self.update_status(f"{label}路径：总点数 {len(positions)}，采样点数 {len(sampled_points)}")
            for n, pos in sampled_points:
                self.update_status(f"{label}路径采样点 P{n}: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}]")
        except Exception:
            pass

    def _visualize_collision_points(self, collision_pairs):
        """将碰撞的环境物体显示为红色（机械臂不高亮，地面不着色）；保存原色时有RGBA兜底，保证能恢复。优化版本减少重复操作。"""
        if not hasattr(self, 'original_colors'):
            self.original_colors = {}

        # 获取机器人ID和地面ID
        robot_id = self.arm_controller.robot_loader.robot_id
        ground_id = getattr(self.environment, 'ground_plane_id', None)

        # 只收集需要高亮的环境障碍物部件（不包括机械臂）
        obstacle_parts_to_highlight = set()

        # 收集需要高亮的环境部件（排除机械臂和地面）
        for robot_link, obstacle_id, obstacle_link in collision_pairs:
            # 只高亮环境物体，不高亮机械臂
            if obstacle_id >= 0 and (ground_id is None or obstacle_id != ground_id):
                obstacle_parts_to_highlight.add((obstacle_id, obstacle_link))

        # 批量处理障碍物高亮
        obstacle_visual_cache = {}
        for obstacle_id, obstacle_link in obstacle_parts_to_highlight:
            try:
                # 缓存障碍物的视觉数据
                if obstacle_id not in obstacle_visual_cache:
                    try:
                        visual_data = p.getVisualShapeData(obstacle_id, physicsClientId=self.physics_client)
                        obstacle_visual_cache[obstacle_id] = {data[1]: data[7] for data in visual_data} if visual_data else {}
                    except Exception:
                        obstacle_visual_cache[obstacle_id] = {}

                # 保存原始颜色
                key = (obstacle_id, obstacle_link)
                if key not in self.original_colors:
                    visual_dict = obstacle_visual_cache[obstacle_id]
                    if obstacle_link is not None and obstacle_link >= 0:
                        rgba = visual_dict.get(obstacle_link)
                    else:
                        rgba = visual_dict.get(-1) or (list(visual_dict.values())[0] if visual_dict else None)
                    
                    if not isinstance(rgba, (list, tuple)) or len(rgba) != 4:
                        rgba = [0.8, 0.8, 0.8, 1.0]  # 兜底：浅灰
                    self.original_colors[key] = list(rgba)

                # 设置为红色
                link_index = -1 if obstacle_link is None or obstacle_link < 0 else obstacle_link
                p.changeVisualShape(
                    obstacle_id,
                    link_index,
                    rgbaColor=[1, 0, 0, 1],  # 红色
                    physicsClientId=self.physics_client
                )
            except Exception:
                pass

        # 只在有实际碰撞时才更新状态信息
        if collision_pairs:
            self.update_status(f"实时碰撞检测：{len(collision_pairs)} 对碰撞")

    def _clear_visualizations(self):
        """清除所有可视化元素（一次性清除，不逐项刷新）"""
        try:
            # 一次性清除所有调试可视化元素（线段、文本等）
            p.removeAllUserDebugItems(physicsClientId=self.physics_client)
        except Exception:
            # 兼容旧版本或异常时，逐项清理
            if hasattr(self, 'path_visualization'):
                for line_id in self.path_visualization:
                    try:
                        p.removeUserDebugItem(line_id)
                    except Exception:
                        pass
            if hasattr(self, 'debug_text_items'):
                for item_id in self.debug_text_items:
                    try:
                        p.removeUserDebugItem(item_id)
                    except Exception:
                        pass
        
        # 同步本地缓存
        if hasattr(self, 'path_visualization'):
            self.path_visualization = []
        if hasattr(self, 'debug_text_items'):
            self.debug_text_items = []

        # 清除点标记（实体body，无全局清除API，尽量快速清空）
        if hasattr(self, 'point_markers'):
            for marker_id in self.point_markers:
                try:
                    p.removeBody(marker_id, physicsClientId=self.physics_client)
                except Exception:
                    pass
            self.point_markers = []

        # 恢复原始颜色（批量处理以提高性能）
        if hasattr(self, 'original_colors') and self.original_colors:
            # 按body_id分组，减少API调用次数
            bodies_to_restore = {}
            for (body_id, link_index), color in self.original_colors.items():
                if body_id not in bodies_to_restore:
                    bodies_to_restore[body_id] = []
                bodies_to_restore[body_id].append((link_index, color))
            
            # 批量恢复每个body的所有链接颜色
            for body_id, links in bodies_to_restore.items():
                try:
                    for link_index, color in links:
                        p.changeVisualShape(
                            body_id,
                            link_index,
                            rgbaColor=color,
                            physicsClientId=self.physics_client
                        )
                except Exception:
                    pass  # 物体可能已被删除
            self.original_colors = {}

    def _add_point_markers(self, object_pos, point_a_pos, point_b_pos):
        """添加任务点标记"""
        if not hasattr(self, 'point_markers'):
            self.point_markers = []
        if not hasattr(self, 'debug_text_items'):
            self.debug_text_items = []

        # 物体标记 - 橙色
        sphere_obj = p.createVisualShape(
            p.GEOM_SPHERE,
            radius=TASK_MARKER_RADIUS,
            rgbaColor=[1, 0.5, 0, 0.8],
            physicsClientId=self.physics_client
        )
        marker_obj = p.createMultiBody(
            baseVisualShapeIndex=sphere_obj,
            basePosition=object_pos,
            physicsClientId=self.physics_client
        )
        self.point_markers.append(marker_obj)

        # A点标记 - 黄色
        sphere_a = p.createVisualShape(
            p.GEOM_SPHERE,
            radius=TASK_MARKER_RADIUS,
            rgbaColor=[1, 1, 0, 0.8],
            physicsClientId=self.physics_client
        )
        marker_a = p.createMultiBody(
            baseVisualShapeIndex=sphere_a,
            basePosition=point_a_pos,
            physicsClientId=self.physics_client
        )
        self.point_markers.append(marker_a)

        # B点标记 - 红色
        sphere_b = p.createVisualShape(
            p.GEOM_SPHERE,
            radius=TASK_MARKER_RADIUS,
            rgbaColor=[1, 0, 0, 0.8],
            physicsClientId=self.physics_client
        )
        marker_b = p.createMultiBody(
            baseVisualShapeIndex=sphere_b,
            basePosition=point_b_pos,
            physicsClientId=self.physics_client
        )
        self.point_markers.append(marker_b)

        # 新增：任务点文本标签加入可清理列表
        try:
            txt_obj = p.addUserDebugText("物体", object_pos, textColorRGB=[1, 0.5, 0], textSize=1.5, physicsClientId=self.physics_client)
            self.debug_text_items.append(txt_obj)
            txt_a = p.addUserDebugText("A", point_a_pos, textColorRGB=[1, 1, 0], textSize=1.5, physicsClientId=self.physics_client)
            self.debug_text_items.append(txt_a)
            txt_b = p.addUserDebugText("B", point_b_pos, textColorRGB=[1, 0, 0], textSize=1.5, physicsClientId=self.physics_client)
            self.debug_text_items.append(txt_b)
        except Exception:
            pass

        # 日志输出：物体、A点、B点位置
        try:
            self.update_status(f"物体位置: [{object_pos[0]:.3f}, {object_pos[1]:.3f}, {object_pos[2]:.3f}]")
            self.update_status(f"A 点位置: [{point_a_pos[0]:.3f}, {point_a_pos[1]:.3f}, {point_a_pos[2]:.3f}]")
            self.update_status(f"B 点位置: [{point_b_pos[0]:.3f}, {point_b_pos[1]:.3f}, {point_b_pos[2]:.3f}]")
        except Exception:
            pass
    
    def _reset_camera_view(self):
        """Reset camera to default view"""
        try:
            # 使用UI常量作为默认相机设置
            camera_config = UIConstants.CAMERA_DEFAULTS
            
            p.resetDebugVisualizerCamera(
                cameraDistance=camera_config["distance"],
                cameraYaw=camera_config["yaw"],
                cameraPitch=camera_config["pitch"],
                cameraTargetPosition=camera_config["target"],
                physicsClientId=self.physics_client
            )
        except Exception as e:
            # Re-raise exception for proper error handling
            raise Exception(f"重置相机视角失败: {e}")
    
    def update_status(self, message: str):
        """Update status display with copyable text"""
        if hasattr(self, 'log_text'):
            # Enable text widget to add content
            self.log_text.config(state=tk.NORMAL)
            # Add timestamp and message
            timestamp = time.strftime("%H:%M:%S")
            self.log_text.insert(tk.END, f"[{timestamp}] {message}\n")
            # Auto-scroll to bottom
            self.log_text.see(tk.END)
            # Make read-only again but still selectable
            self.log_text.config(state=tk.DISABLED)

    # ===== 导入/导出功能 =====
    def export_data(self):
        """导出最近一次优化后的路径为 JSON 或 CSV"""
        try:
            if not self.last_optimized_path or len(self.last_optimized_path) == 0:
                ErrorHandler.show_warning("无法导出", "请先执行路径规划，生成可导出的路径")
                return

            filename = filedialog.asksaveasfilename(
                title="导出数据为 JSON 或 CSV",
                defaultextension=".json",
                filetypes=[("JSON 文件", "*.json"), ("CSV 文件", "*.csv"), ("所有文件", "*.*")]
            )
            if not filename:
                return

            path = self.last_optimized_path
            if filename.lower().endswith('.csv'):
                joint_count = len(path[0])
                headers = [f"joint_{i+1}" for i in range(joint_count)]
                with open(filename, 'w', newline='', encoding='utf-8') as f:
                    writer = csv.writer(f)
                    writer.writerow(headers)
                    for row in path:
                        writer.writerow([float(x) for x in row])
                self.update_status(f"已导出 CSV：{os.path.basename(filename)}，点数：{len(path)}")
                ErrorHandler.show_info("导出成功", f"CSV 已保存：\n{filename}")
                return

            data = {
                "type": "optimized_path",
                "version": "1.0",
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "task_points": self.last_task_points or self.config_loader.get_task_points(),
                "path": path
            }
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            self.update_status(f"已导出 JSON：{os.path.basename(filename)}，点数：{len(path)}")
            ErrorHandler.show_info("导出成功", f"JSON 已保存：\n{filename}")
        except Exception as e:
            ErrorHandler.show_error("导出错误", f"导出失败：{e}")

    def import_data(self):
        """导入路径数据（JSON 或 CSV），并进行可视化与缓存"""
        try:
            filename = filedialog.askopenfilename(
                title="导入路径数据（JSON/CSV）",
                filetypes=[("JSON/CSV 文件", "*.json *.csv"), ("JSON 文件", "*.json"), ("CSV 文件", "*.csv"), ("所有文件", "*.*")]
            )
            if not filename:
                return

            path = None
            task_points = None
            if filename.lower().endswith('.csv'):
                path = []
                with open(filename, 'r', encoding='utf-8') as f:
                    reader = csv.reader(f)
                    rows = list(reader)
                    start_idx = 1 if rows and any(not (cell.replace('.', '', 1).lstrip('-').isdigit()) for cell in rows[0]) else 0
                    for row in rows[start_idx:]:
                        if not row:
                            continue
                        try:
                            path.append([float(x) for x in row])
                        except ValueError:
                            continue
            else:
                with open(filename, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                if isinstance(data, dict):
                    if 'path' in data and isinstance(data['path'], list):
                        path = data['path']
                    elif 'optimized_path' in data and isinstance(data['optimized_path'], list):
                        path = data['optimized_path']
                    elif 'path_data' in data and isinstance(data['path_data'], dict) and isinstance(data['path_data'].get('planned_path'), list):
                        path = data['path_data']['planned_path']
                    if 'task_points' in data:
                        task_points = data['task_points']
                    elif 'metadata' in data and isinstance(data['metadata'], dict) and 'task_points' in data['metadata']:
                        task_points = data['metadata']['task_points']

            if not path or not isinstance(path, list):
                ErrorHandler.show_error("导入错误", "未在文件中找到有效的路径数据")
                return

            self.last_optimized_path = path
            self.last_task_points = task_points or self.config_loader.get_task_points()

            # 在批量渲染期间关闭渲染，避免逐项加载闪烁
            try:
                p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0, physicsClientId=self.physics_client)
            except Exception:
                pass
            try:
                self._clear_visualizations()
                self._visualize_path_segment(self.last_optimized_path, PATH_COLOR, "导入的路径")
                try:
                    tp = self.last_task_points
                    if tp:
                        object_pos = tp.get('object') or tp.get('object_position') or (tp.get('transport_object') and tp['transport_object'].get('initial_position'))
                        point_a = tp.get('point_A', {}).get('position') if isinstance(tp.get('point_A'), dict) else tp.get('point_A')
                        point_b = tp.get('point_B', {}).get('position') if isinstance(tp.get('point_B'), dict) else tp.get('point_B')
                        if object_pos and point_a and point_b:
                            self._add_point_markers(object_pos, point_a, point_b)
                except Exception:
                    pass
            finally:
                try:
                    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1, physicsClientId=self.physics_client)
                except Exception:
                    pass

            self.update_status(f"已导入路径：{os.path.basename(filename)}，点数：{len(self.last_optimized_path)}")
        except Exception as e:
            ErrorHandler.show_error("导入错误", f"导入失败：{e}")

    def play_recording(self):
        """开始回放录制"""
        if self.player.start_playback():
            self.play_btn.config(text="停止", command=self.stop_playback)
            self.pause_play_btn.config(state=tk.NORMAL)

            # 显示录制的路径（如果存在）
            planned_path = self.player.get_planned_path()
            if planned_path:
                # 清除旧的路径可视化
                if hasattr(self, 'path_visualization'):
                    for line_id in self.path_visualization:
                        p.removeUserDebugItem(line_id)
                    self.path_visualization = []
                # 显示录制的规划路径
                self._visualize_path_segment(planned_path, [0.2, 0.5, 0.2], "录制的路径")

                # 重建任务点标记（从录制元数据）
                metadata = self.player.get_recording_metadata()
                if metadata and 'task_points' in metadata:
                    task_points = metadata['task_points']
                    object_pos = task_points.get('transport_object', {}).get('initial_position')
                    point_a = task_points.get('point_a')
                    point_b = task_points.get('point_b')

                    if object_pos and point_a and point_b:
                        self._add_point_markers(object_pos, point_a, point_b)

                self.update_status("开始回放录制（已显示规划路径）")
            else:
                self.update_status("开始回放录制（无路径数据）")

            # 开始回放循环
            self._playback_loop()
        else:
            ErrorHandler.show_error("回放错误", "无法开始回放，请先加载录制文件")

    def pause_recording(self):
        """暂停/恢复回放"""
        if self.player.is_paused:
            self.player.resume_playback()
            self.pause_play_btn.config(text="暂停")
            self.update_status("回放已恢复")
        else:
            self.player.pause_playback()
            self.pause_play_btn.config(text="继续")
            self.update_status("回放已暂停")

    def stop_playback(self):
        """停止回放"""
        self.player.stop_playback()
        self.play_btn.config(text="播放", command=self.play_recording)
        self.pause_play_btn.config(text="暂停", state=tk.DISABLED)
        self.update_status("回放已停止")

    def _playback_loop(self):
        """回放循环（在主线程中运行）"""
        if not self.player.is_playing:
            return

        # 应用当前帧到仿真环境
        try:
            transport_object_id = getattr(self.environment, 'transport_object_id', None)
            self.player.apply_frame_to_simulation(
                self.arm_controller,
                self.physics_client,
                self.arm_controller.robot_loader.robot_id if self.arm_controller and self.arm_controller.robot_loader else None,
                transport_object_id
            )

            # 执行仿真步进
            p.stepSimulation(physicsClientId=self.physics_client)

        except Exception as e:
            self.update_status(f"回放错误: {str(e)}")
            self.stop_playback()
            return

        # 继续下一帧
        if self.player.is_playing:
            self.root.after(33, self._playback_loop)  # 约30fps
        else:
            self.stop_playback()

    def _integrate_recording_into_execution(self):
        """将录制功能集成到路径执行中"""
        if not self.recorder.is_recording:
            return

        # 记录当前帧数据
        try:
            joint_positions = self.arm_controller.get_current_joint_positions()

            transport_object_config = self.config_loader.get_full_config()['transport_object']
            object_position = transport_object_config['initial_position']

            # 如果物体已被吸附，获取其当前位置
            if hasattr(self, 'environment') and hasattr(self.environment, 'transport_object_id'):
                if self.environment.transport_object_id is not None:
                    object_state = p.getBasePositionAndOrientation(
                        self.environment.transport_object_id,
                        physicsClientId=self.physics_client
                    )
                    object_position = list(object_state[0])

            self.recorder.record_frame(
                joint_positions,
                object_position,
                self.physics_client,
                self.arm_controller.robot_loader.robot_id,
                self.arm_controller.robot_loader.end_effector_index
            )

        except Exception as e:
            # 静默处理录制错误，不影响主执行流程
            pass

    def on_closing(self):
        """Handle window closing"""
        if ErrorHandler.ask_ok_cancel("退出", "是否退出仿真？"):
            try:
                # Stop simulation
                self.simulation_running = False
                
                # Cleanup
                if self.environment:
                    self.environment.cleanup()
                
                # Disconnect PyBullet
                if self.physics_client is not None:
                    p.disconnect(self.physics_client)
                
            except Exception as e:
                # Log cleanup failure but still close
                print(f"Cleanup error: {e}")
            
            self.root.destroy()
    
    # ================= Drag-EEF helpers =================



    def _restore_original_colors(self):
        """高效恢复原始颜色（批量处理）"""
        if not hasattr(self, 'original_colors') or not self.original_colors:
            return
        
        # 按body_id分组，减少API调用次数
        bodies_to_restore = {}
        for (body_id, link_index), color in self.original_colors.items():
            if body_id not in bodies_to_restore:
                bodies_to_restore[body_id] = []
            bodies_to_restore[body_id].append((link_index, color))
        
        # 批量恢复每个body的所有链接颜色
        for body_id, links in bodies_to_restore.items():
            try:
                for link_index, color in links:
                    p.changeVisualShape(
                        body_id,
                        link_index,
                        rgbaColor=color,
                        physicsClientId=self.physics_client
                    )
            except Exception:
                pass  # 物体可能已被删除
        
        self.original_colors = {}

    def _check_and_visualize_collisions(self):
        """实时碰撞检测和可视化（优化版本）- 仅检测真实接触，提供实时红色高亮"""
        # 优化节流，提高实时性
        now = time.time()
        if hasattr(self, "_last_collision_check_time") and (now - getattr(self, "_last_collision_check_time", 0) < self.collision_check_interval):
            return
        self._last_collision_check_time = now

        # 依赖检查
        if not self.arm_controller or not self.arm_controller.is_initialized:
            return
        if not hasattr(self, "environment") or self.environment is None:
            return

        try:
            robot_id = self.arm_controller.robot_loader.robot_id
            # 收集真实接触点（不包括自碰撞）
            contact_pairs = []

            # 环境障碍物碰撞检测
            env = self.environment
            obstacles = list(getattr(env, '_wall_part_ids', []) or [])
            transport_id = getattr(env, 'transport_object_id', None)
            if transport_id is not None:
                obstacles.append(transport_id)
                
            for obs_id in obstacles:
                try:
                    cps = p.getContactPoints(robot_id, int(obs_id), physicsClientId=self.physics_client)
                    for cp in cps:
                        rl = int(cp[3]); ol = int(cp[4]) if cp[4] is not None else -1
                        if rl >= 0:
                            contact_pairs.append((rl, int(obs_id), ol if ol >= -1 else -1))
                except Exception:
                    pass

            # 地面碰撞检测（排除基座linkIndex=0）
            ground_id = getattr(env, 'ground_plane_id', None)
            if ground_id is not None:
                try:
                    cps = p.getContactPoints(robot_id, ground_id, physicsClientId=self.physics_client)
                    for cp in cps:
                        if int(cp[3]) > 0:
                            contact_pairs.append((int(cp[3]), ground_id, -1))
                except Exception:
                    pass

            # 转换为集合进行高效比较
            self.current_collision_pairs = set(contact_pairs)
            
            # 只在碰撞状态真正改变时重绘
            if self.current_collision_pairs != self.last_collision_pairs:
                # 恢复之前的颜色
                self._restore_original_colors()
                
                # 如果有新的碰撞，进行高亮
                if self.current_collision_pairs:
                    self._visualize_collision_points(contact_pairs)
                    self.collision_highlight_active = True
                    # 更新状态栏
                    collision_count = len(self.current_collision_pairs)
                    self.update_status(f"检测到 {collision_count} 个碰撞点")
                else:
                    self.collision_highlight_active = False
                    self.update_status("无碰撞")
                
                # 更新状态记录
                self.last_collision_pairs = self.current_collision_pairs.copy()
                    
        except Exception:
            # 避免可视化异常影响仿真循环
            pass

    def run(self):
        """Start the main window"""
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
        self.root.mainloop()

if __name__ == "__main__":
    # Test the main window directly
    app = MainWindow()
    app.run()