import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import pybullet as p
import pybullet_data
import threading
import time
from typing import Dict, Any
import sys
import os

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

# GUI设置
DEFAULT_WINDOW_SIZE = "1200x800"

# 相机默认设置
DEFAULT_CAMERA_DISTANCE = 4.0
DEFAULT_CAMERA_YAW = 45
DEFAULT_CAMERA_PITCH = -30
DEFAULT_CAMERA_TARGET = [0, 0, 0]


class MainWindow:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("Robotic Arm Simulation - Feasibility Test")
        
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
        self.planned_path = None
        
        # Simulation state
        self.simulation_running = False
        self.simulation_thread = None
        
        # Create GUI
        self._create_control_panel()
        self._create_log_panel()
        self._create_bottom_panel()
        
        # Initialize simulation
        self.initialize_simulation()
        
    def _setup_window_geometry(self):
        """Setup window geometry from defaults"""
        self.root.geometry(DEFAULT_WINDOW_SIZE)
    
    def _create_control_panel(self):
        """Create control panel on the left side"""
        # Create main frame
        self.main_frame = tk.Frame(self.root)
        self.main_frame.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)
        
        # Left panel - Control panel
        left_panel = tk.Frame(self.main_frame, width=300)
        left_panel.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 10))
        
        # Title
        title_label = tk.Label(left_panel, text="Control Panel", 
                              font=("Arial", 14, "bold"))
        title_label.pack(pady=(0, 10))
        
        # Configuration section
        config_frame = tk.LabelFrame(left_panel, text="Configuration", padx=10, pady=10)
        config_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.config_btn = tk.Button(config_frame, text="Open Config Manager",
                                   command=self.open_config_window,
                                   bg="#2196F3", fg="white", padx=10, pady=5)
        self.config_btn.pack(fill=tk.X)
        
        self.reload_btn = tk.Button(config_frame, text="Reload Config",
                                   command=self.reload_configuration,
                                   padx=10, pady=5)
        self.reload_btn.pack(fill=tk.X, pady=(5, 0))
        
        # Simulation control section
        control_frame = tk.LabelFrame(left_panel, text="Simulation Control", padx=10, pady=10)
        control_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.start_btn = tk.Button(control_frame, text="Start Simulation",
                                  command=self.start_simulation,
                                  bg="#4CAF50", fg="white", padx=10, pady=5)
        self.start_btn.pack(fill=tk.X)
        
        self.pause_btn = tk.Button(control_frame, text="Pause Simulation",
                                  command=self.pause_simulation,
                                  state=tk.DISABLED, padx=10, pady=5)
        self.pause_btn.pack(fill=tk.X, pady=(5, 0))
        
        self.reset_btn = tk.Button(control_frame, text="Reset Environment",
                                  command=self.reset_environment,
                                  bg="#FF9800", fg="white", padx=10, pady=5)
        self.reset_btn.pack(fill=tk.X, pady=(5, 0))
        
        # Reachability test section
        test_frame = tk.LabelFrame(left_panel, text="Reachability Test", padx=10, pady=10)
        test_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.test_btn = tk.Button(test_frame, text="Test Reachability",
                                command=self.test_reachability,
                                bg="#9C27B0", fg="white", padx=10, pady=5)
        self.test_btn.pack(fill=tk.X)
        
        tk.Label(test_frame, text="Check if A and B points are reachable",
                font=("Arial", 9)).pack(pady=(5, 0))
        
        # Path planning section
        planning_frame = tk.LabelFrame(left_panel, text="Path Planning", padx=10, pady=10)
        planning_frame.pack(fill=tk.X, pady=(0, 10))
        
        self.plan_btn = tk.Button(planning_frame, text="Plan Path (AI RRT*)",
                                command=self.plan_path,
                                bg="#00BCD4", fg="white", padx=10, pady=5)
        self.plan_btn.pack(fill=tk.X)
        
        self.execute_btn = tk.Button(planning_frame, text="Execute Path",
                                    command=self.execute_path,
                                    bg="#8BC34A", fg="white", padx=10, pady=5,
                                    state=tk.DISABLED)
        self.execute_btn.pack(fill=tk.X, pady=(5, 0))
        
        tk.Label(planning_frame, text="Plan and execute path through hole",
                font=("Arial", 9)).pack(pady=(5, 0))
        
        # Status section
        status_frame = tk.LabelFrame(left_panel, text="Status", padx=10, pady=10)
        status_frame.pack(fill=tk.X, pady=(0, 10))
        
        # Robot status
        tk.Label(status_frame, text="Robot:", font=("Arial", 9, "bold")).grid(row=0, column=0, sticky="w")
        self.robot_status = tk.Label(status_frame, text="Not Loaded", fg="red")
        self.robot_status.grid(row=0, column=1, sticky="w", padx=(5, 0))
        
        # Environment status
        tk.Label(status_frame, text="Environment:", font=("Arial", 9, "bold")).grid(row=1, column=0, sticky="w")
        self.env_status = tk.Label(status_frame, text="Not Loaded", fg="red")
        self.env_status.grid(row=1, column=1, sticky="w", padx=(5, 0))
        
        # Simulation status
        tk.Label(status_frame, text="Simulation:", font=("Arial", 9, "bold")).grid(row=2, column=0, sticky="w")
        self.sim_status = tk.Label(status_frame, text="Stopped", fg="orange")
        self.sim_status.grid(row=2, column=1, sticky="w", padx=(5, 0))
        
    
    def _create_log_panel(self):
        """Create log panel with copyable text"""
        from tkinter import scrolledtext
        
        # Right panel - Log display
        right_panel = tk.Frame(self.main_frame)
        right_panel.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        # Log display frame
        log_label = tk.Label(right_panel, text="System Log", font=("Arial", 12, "bold"))
        log_label.pack(pady=(0, 5))
        
        # Scrollable text widget for logs (can select and copy)
        self.log_text = scrolledtext.ScrolledText(right_panel, height=25, wrap=tk.WORD)
        self.log_text.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Make it read-only initially but still selectable
        self.log_text.config(state=tk.DISABLED)
    
    def _create_bottom_panel(self):
        """Create bottom panel with viewer info and exit button"""
        bottom_frame = tk.Frame(self.root)
        bottom_frame.pack(fill=tk.X, padx=10, pady=(0, 10))
        
        tk.Label(bottom_frame, text="PyBullet Viewer:", font=("Arial", 9, "bold")).pack(side=tk.LEFT, padx=(0, 5))
        tk.Label(bottom_frame, text="Use external PyBullet GUI window for 3D visualization", 
                fg="gray").pack(side=tk.LEFT)
        
        # Exit button
        exit_btn = tk.Button(bottom_frame, text="Exit", command=self.on_closing,
                           bg="#f44336", fg="white", padx=20)
        exit_btn.pack(side=tk.RIGHT)
    
    def initialize_simulation(self):
        """Initialize PyBullet simulation"""
        try:
            # Connect to PyBullet in GUI mode
            self.physics_client = p.connect(p.GUI)
            p.setAdditionalSearchPath(pybullet_data.getDataPath())
            
            # Configure visualization
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 1)
            p.configureDebugVisualizer(p.COV_ENABLE_SHADOWS, 1)
            p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
            
            # Set camera from config or defaults
            self._reset_camera_view()
            
            # Load configuration
            self.config_loader = ConfigLoader()
            
            # Setup environment
            self.environment = Environment(self.config_loader, self.physics_client)
            self.environment.setup_environment()
            self.env_status.config(text="Loaded", fg="green")
            
            # Initialize arm controller
            self.arm_controller = create_arm_controller(self.config_loader, self.physics_client)
            self.robot_status.config(text="Loaded", fg="green")
            
            # Initialize path planning components
            self._initialize_planning_components()
            
            self.update_status("System ready")
            
        except Exception as e:
            self.update_status(f"Initialization failed: {e}")
            messagebox.showerror("Initialization Error", f"Failed to initialize simulation:\n{e}")
    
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
        self.update_status("Applying configuration...")
        
        try:
            # Save current robot state if exists
            robot_state = None
            if self.arm_controller and self.arm_controller.is_initialized:
                robot_state = self.arm_controller.get_current_joint_states()
            
            # Clear current environment
            if self.environment:
                self.environment.cleanup()
            
            # Clear current robot
            if self.arm_controller and hasattr(self.arm_controller, 'robot_loader') and self.arm_controller.robot_loader:
                if self.arm_controller.robot_loader.robot_id is not None:
                    try:
                        p.removeBody(self.arm_controller.robot_loader.robot_id, physicsClientId=self.physics_client)
                    except:
                        pass  # Robot might already be removed
            
            # Create new ConfigLoader with updated configuration
            self.config_loader = ConfigLoader()
            # Update the config loader's internal config directly
            self.config_loader._config = new_config
            
            # Recreate environment
            self.environment = Environment(self.config_loader, self.physics_client)
            self.environment.setup_environment()
            
            # Recreate arm controller
            self.arm_controller = create_arm_controller(self.config_loader, self.physics_client)
            
            # Reinitialize path planning components with new arm controller
            self._initialize_planning_components()
            
            # Restore robot state if available
            if robot_state:
                try:
                    positions = [state['position'] for state in robot_state.values()]
                    self.arm_controller.move_to_joint_positions(positions)
                except Exception:
                    # State restoration failed, continue with defaults
                    pass
            
            self.update_status("Configuration applied")
            
        except Exception as e:
            self.update_status(f"Configuration error: {e}")
            messagebox.showerror("Configuration Error", f"Failed to apply configuration:\n{e}")
    
    def reload_configuration(self):
        """Reload configuration from file"""
        try:
            self.config_loader = ConfigLoader()
            self.on_config_applied(self.config_loader.get_full_config())
            self.update_status("Configuration reloaded")
        except Exception as e:
            self.update_status(f"Reload failed: {e}")
    
    def start_simulation(self):
        """Start simulation loop"""
        if not self.simulation_running:
            self.simulation_running = True
            self.sim_status.config(text="Running", fg="green")
            self.start_btn.config(state=tk.DISABLED)
            self.pause_btn.config(state=tk.NORMAL)
            
            # Start simulation thread
            self.simulation_thread = threading.Thread(target=self.simulation_loop, daemon=True)
            self.simulation_thread.start()
            
            self.update_status("Simulation running")
    
    def pause_simulation(self):
        """Pause simulation loop"""
        if self.simulation_running:
            self.simulation_running = False
            self.sim_status.config(text="Paused", fg="orange")
            self.start_btn.config(state=tk.NORMAL)
            self.pause_btn.config(state=tk.DISABLED)
            self.update_status("Simulation paused")
    
    def simulation_loop(self):
        """Main simulation loop (runs in separate thread)"""
        while self.simulation_running:
            try:
                p.stepSimulation(physicsClientId=self.physics_client)
                # Get timestep from config
                timestep = self.config_loader.get_full_config().get('simulation', {}).get('timestep', 0.01)
                time.sleep(timestep)
            except Exception as e:
                self.update_status(f"Simulation error: {e}")
                self.simulation_running = False
                break
    
    def reset_environment(self):
        """Reset environment to initial state"""
        try:
            # Reset robot to home position
            if self.arm_controller and self.arm_controller.is_initialized:
                self.arm_controller.reset_to_home_position()
            
            # Reset environment objects
            if self.environment:
                self.environment.reset_environment()
            
            # Clear path visualization
            if hasattr(self, 'path_visualization'):
                for line_id in self.path_visualization:
                    p.removeUserDebugItem(line_id)
                self.path_visualization = []
            
            # Clear point markers
            if hasattr(self, 'point_markers'):
                for marker_id in self.point_markers:
                    p.removeBody(marker_id)
                self.point_markers = []
            
            # Reset planned path
            self.planned_path = None
            self.execute_btn.config(state=tk.DISABLED)
            
            # Reset camera
            self._reset_camera_view()
            
            self.update_status("Environment reset")
            
        except Exception as e:
            self.update_status(f"Reset failed: {e}")
    
    def test_reachability(self):
        """Test reachability of task points"""
        self.update_status("Testing reachability...")
        
        try:
            # Get task points
            task_points = self.config_loader.get_task_points()
            point_a = task_points['point_A']['position']
            point_b = task_points['point_B']['position']
            
            # Perform reachability check - this will expose the KDL problem
            self._check_reachability(point_a, point_b)
            
        except Exception as e:
            import traceback
            error_msg = f"Reachability test failed: {str(e)}"
            self.update_status(error_msg)
            print(f"ERROR: {error_msg}")
            print("Full traceback:")
            traceback.print_exc()
    
    def _check_reachability(self, point_a, point_b):
        """Check if points are reachable by the robot using KDL kinematics"""
        try:
            # Use ArmController's precise reachability checking with KDL
            # This will call KDL inverse kinematics and expose any problems
            a_reachable = self.arm_controller.check_workspace_reachability(point_a)
            b_reachable = self.arm_controller.check_workspace_reachability(point_b)
            
            # Get detailed results
            results = []
            if a_reachable:
                results.append("Point A: Reachable")
            else:
                results.append("Point A: Not reachable")
            
            if b_reachable:
                results.append("Point B: Reachable")
            else:
                results.append("Point B: Not reachable")
            
            # Update status based on results
            if a_reachable and b_reachable:
                self.update_status("Both points are reachable")
            else:
                self.update_status(f"Reachability: {', '.join(results)}")
                
        except Exception as e:
            import traceback
            error_msg = f"Reachability check failed: {str(e)}"
            self.update_status(error_msg)
            print(f"ERROR in _check_reachability: {error_msg}")
            print("Full traceback:")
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
            self.update_status("Path planning components initialized")
        except Exception as e:
            self.update_status(f"Failed to initialize planning components: {e}")
    
    def plan_path(self):
        """Plan path from A to B through hole using AI RRT*"""
        self.update_status("Starting AI RRT* path planning...")
        # 暂停仿真线程，避免规划期间并发 step 引入副作用
        was_running = self.simulation_running
        if was_running:
            self.pause_simulation()
        
        try:
            # Get task points and object position
            task_points = self.config_loader.get_task_points()
            point_a = task_points['point_A']['position']
            point_b = task_points['point_B']['position']
            
            # Get transport object position from config
            transport_object_config = self.config_loader.get_full_config()['transport_object']
            object_position = transport_object_config['initial_position']
            
            # Get current joint configuration
            current_config = self.arm_controller.get_current_joint_positions()
            
            # Convert points to joint configurations using inverse kinematics
            self.update_status("Computing target configurations...")
            
            # Object position configuration
            config_object = self.arm_controller.inverse_kinematics(object_position, seed_angles=current_config)
            if config_object is None:
                raise RuntimeError("Cannot find joint configuration for object position")
            
            # A point configuration
            config_a = self.arm_controller.inverse_kinematics(point_a, seed_angles=config_object)
            if config_a is None:
                raise RuntimeError("Cannot find joint configuration for point A")
            
            # B point configuration
            config_b = self.arm_controller.inverse_kinematics(point_b, seed_angles=config_a)
            if config_b is None:
                raise RuntimeError("Cannot find joint configuration for point B")
            
            # Plan three path segments
            # Segment 1: Current position to object (ignore transport object collision)
            self.update_status("Planning path from current position to object...")
            # Temporarily ignore transport object for approaching it
            self.collision_checker.ignore_transport_object = True
            try:
                path_to_object = self.path_planner.plan_auto(current_config, config_object)
            finally:
                # Restore collision checking for transport object
                self.collision_checker.ignore_transport_object = False
            
            # Segment 2: Object to A
            self.update_status("Planning path from object to A...")
            path_object_to_a = self.path_planner.plan_auto(config_object, config_a)
            
            # Segment 3: A to B (通用避障；若配置要求强制穿洞，内部会选择穿洞策略)
            self.update_status("Planning path from A to B...")
            path_a_to_b = self.path_planner.plan_auto(config_a, config_b)
            
            # Optimize paths separately to maintain segment information
            self.update_status("Optimizing path segments...")
            # Optimize path to object (ignore transport object collision)
            self.collision_checker.ignore_transport_object = True
            try:
                optimized_path_to_object = self.path_optimizer.optimize_path(path_to_object, self.collision_checker)
            finally:
                self.collision_checker.ignore_transport_object = False
            
            optimized_path_object_to_a = self.path_optimizer.optimize_path(path_object_to_a, self.collision_checker)
            optimized_path_a_to_b = self.path_optimizer.optimize_path(path_a_to_b, self.collision_checker)
            
            # Merge optimized paths (remove duplicate points)
            self.planned_path = (optimized_path_to_object[:-1] + 
                               optimized_path_object_to_a[:-1] + 
                               optimized_path_a_to_b)
            
            # Store segment boundaries
            self.object_index = len(optimized_path_to_object) - 1
            self.point_a_index = self.object_index + len(optimized_path_object_to_a) - 1
            path_length = len(self.planned_path)
            self.update_status(f"Path planning successful! Full path contains {path_length} waypoints")
            
            # Enable execute button
            self.execute_btn.config(state=tk.NORMAL)
            
            # Visualize path with segments
            self._visualize_path(self.planned_path)

        except Exception as e:
            import traceback
            self.update_status(f"Path planning failed: {str(e)}")
            print("Full traceback:")
            traceback.print_exc()
            self.planned_path = None
            self.execute_btn.config(state=tk.DISABLED)
        finally:
            # 规划完成后恢复仿真运行状态
            if was_running:
                self.start_simulation()
    
    def execute_path(self):
        """Execute three independent path segments"""
        self.update_status("Starting three-stage independent execution...")
        
        try:
            # Get task points and object position
            task_points = self.config_loader.get_task_points()
            point_a = task_points['point_A']['position']
            point_b = task_points['point_B']['position']
            transport_object_config = self.config_loader.get_full_config()['transport_object']
            object_position = transport_object_config['initial_position']
            
            # Stage 1: Current position to object (independent planning & execution)
            self.update_status("Stage 1: Planning path to object...")
            current_config = self.arm_controller.get_current_joint_positions()
            
            config_object = self.arm_controller.inverse_kinematics(object_position, seed_angles=current_config)
            if config_object is None:
                raise RuntimeError("Cannot find joint configuration for object position")
            
            self.collision_checker.ignore_transport_object = True
            try:
                path_to_object = self.path_planner.plan_auto(current_config, config_object)
            finally:
                self.collision_checker.ignore_transport_object = False
            
            self.update_status("Stage 1: Moving to object...")
            success = self.path_executor.execute_path(path_to_object, gripper_action=None)
            if not success:
                raise RuntimeError("Stage 1 failed: Could not reach object")
            
            # Close gripper
            self.update_status("Closing gripper at object...")
            if hasattr(self.arm_controller, 'close_gripper'):
                self.arm_controller.close_gripper()
            import time
            time.sleep(0.5)
            
            # After gripping, ignore transport object collision
            self.collision_checker.ignore_transport_object = True
            
            # Stage 2: Object to A (independent planning & execution)
            self.update_status("Stage 2: Planning path to point A...")
            current_config = self.arm_controller.get_current_joint_positions()
            config_a = self.arm_controller.inverse_kinematics(point_a, seed_angles=current_config)
            if config_a is None:
                raise RuntimeError("Cannot find joint configuration for point A")
            
            path_to_a = self.path_planner.plan_auto(current_config, config_a)
            
            self.update_status("Stage 2: Moving to point A...")
            success = self.path_executor.execute_path(path_to_a, gripper_action=None)
            if not success:
                raise RuntimeError("Stage 2 failed: Could not reach point A")
            
            # Stage 3: A to B (independent planning & execution)
            self.update_status("Stage 3: Planning path to point B...")
            current_config = self.arm_controller.get_current_joint_positions()
            config_b = self.arm_controller.inverse_kinematics(point_b, seed_angles=current_config)
            if config_b is None:
                raise RuntimeError("Cannot find joint configuration for point B")
            
            path_to_b = self.path_planner.plan_auto(current_config, config_b)
            
            self.update_status("Stage 3: Moving to point B...")
            success = self.path_executor.execute_path(path_to_b, gripper_action=None)
            if not success:
                raise RuntimeError("Stage 3 failed: Could not reach point B")
            
            # Open gripper at B
            self.update_status("Opening gripper at point B...")
            if hasattr(self.arm_controller, 'open_gripper'):
                self.arm_controller.open_gripper()
            time.sleep(0.5)
            
            self.update_status("All three stages completed successfully!")
                
        except Exception as e:
            import traceback
            self.update_status(f"Path execution error: {str(e)}")
            print("Full traceback:")
            traceback.print_exc()
        finally:
            # Restore collision checking
            self.collision_checker.ignore_transport_object = False
    
    def _visualize_path(self, path):
        """Visualize the planned path in PyBullet"""
        try:
            # Remove old visualization if exists
            if hasattr(self, 'path_visualization'):
                for line_id in self.path_visualization:
                    p.removeUserDebugItem(line_id)
            
            # Remove old markers if exists
            if hasattr(self, 'point_markers'):
                for marker_id in self.point_markers:
                    p.removeBody(marker_id)
            
            self.path_visualization = []
            self.point_markers = []
            
            # Get task points and object position for markers
            task_points = self.config_loader.get_task_points()
            point_a_pos = task_points['point_A']['position']
            point_b_pos = task_points['point_B']['position']
            object_pos = self.config_loader.get_full_config()['transport_object']['initial_position']
            
            # Draw path as lines between waypoints（仅用 KDL FK 计算，不改仿真状态）
            for i in range(len(path) - 1):
                start_pos, _ = self.arm_controller.forward_kinematics(path[i])
                end_pos, _ = self.arm_controller.forward_kinematics(path[i + 1])
                
                # Choose color based on segment
                if hasattr(self, 'object_index') and i < self.object_index:
                    # Path from initial to object - Purple
                    color = [0.8, 0, 0.8]
                elif hasattr(self, 'point_a_index') and i < self.point_a_index:
                    # Path from object to A - Green
                    color = [0, 1, 0]
                else:
                    # Path from A to B - Blue
                    color = [0, 0, 1]
                
                # Draw line
                line_id = p.addUserDebugLine(
                    start_pos, end_pos, 
                    lineColorRGB=color,
                    lineWidth=2,
                    physicsClientId=self.physics_client
                )
                self.path_visualization.append(line_id)
            
            # Add markers for object, A and B points
            # Marker for object - Orange sphere
            sphere_obj = p.createVisualShape(
                p.GEOM_SPHERE,
                radius=0.05,
                rgbaColor=[1, 0.5, 0, 0.8],  # Orange
                physicsClientId=self.physics_client
            )
            marker_obj = p.createMultiBody(
                baseVisualShapeIndex=sphere_obj,
                basePosition=object_pos,
                physicsClientId=self.physics_client
            )
            self.point_markers.append(marker_obj)
            
            # Marker for point A - Yellow sphere
            sphere_a = p.createVisualShape(
                p.GEOM_SPHERE,
                radius=0.05,
                rgbaColor=[1, 1, 0, 0.8],  # Yellow
                physicsClientId=self.physics_client
            )
            marker_a = p.createMultiBody(
                baseVisualShapeIndex=sphere_a,
                basePosition=point_a_pos,
                physicsClientId=self.physics_client
            )
            self.point_markers.append(marker_a)
            
            # Marker for point B - Red sphere
            sphere_b = p.createVisualShape(
                p.GEOM_SPHERE,
                radius=0.05,
                rgbaColor=[1, 0, 0, 0.8],  # Red
                physicsClientId=self.physics_client
            )
            marker_b = p.createMultiBody(
                baseVisualShapeIndex=sphere_b,
                basePosition=point_b_pos,
                physicsClientId=self.physics_client
            )
            self.point_markers.append(marker_b)
            
            # Add text labels
            p.addUserDebugText(
                "OBJ", object_pos,
                textColorRGB=[1, 0.5, 0],
                textSize=1.5,
                physicsClientId=self.physics_client
            )
            p.addUserDebugText(
                "A", point_a_pos,
                textColorRGB=[1, 1, 0],
                textSize=1.5,
                physicsClientId=self.physics_client
            )
            p.addUserDebugText(
                "B", point_b_pos,
                textColorRGB=[1, 0, 0],
                textSize=1.5,
                physicsClientId=self.physics_client
            )
            
            # 可选：不恢复任何机器人状态（可视化不改状态）
            
        except Exception as e:
            self.update_status(f"Path visualization failed: {e}")
    
    def _reset_camera_view(self):
        """Reset camera to default view"""
        try:
            # 使用文件内常量作为默认相机设置
            distance = DEFAULT_CAMERA_DISTANCE
            yaw = DEFAULT_CAMERA_YAW
            pitch = DEFAULT_CAMERA_PITCH
            target = DEFAULT_CAMERA_TARGET
            
            p.resetDebugVisualizerCamera(
                cameraDistance=distance,
                cameraYaw=yaw,
                cameraPitch=pitch,
                cameraTargetPosition=target,
                physicsClientId=self.physics_client
            )
        except Exception as e:
            # Re-raise exception for proper error handling
            raise Exception(f"Failed to reset camera view: {e}")
    
    def update_status(self, message: str):
        """Update status display with copyable text"""
        import time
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
    
    def on_closing(self):
        """Handle window closing"""
        if messagebox.askokcancel("Quit", "Do you want to quit the simulation?"):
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
    
    def run(self):
        """Start the main window"""
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
        self.root.mainloop()


if __name__ == "__main__":
    # Test the main window directly
    app = MainWindow()
    app.run()
