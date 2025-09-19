import tkinter as tk
import numpy as np
import time
import threading
import pybullet as p
from .ui_utils import UIConstants, UIBuilder, ErrorHandler


class JointControls:
    """关节控制器，负责构建滑块UI与与机器人关节交互"""

    def __init__(self, main_window):
        self.main_window = main_window
        self.joint_frame = None
        self.joint_sliders = []
        self.joint_names = []
        self.last_joint_slider_time = 0.0

    # ============== 对外API（供 MainWindow 调用） ==============
    def attach_to_frame(self, frame: tk.Frame):
        """挂载到已有 joint_frame（由 MainWindow 创建布局容器）"""
        self.joint_frame = frame

    def build_joint_sliders(self):
        return self._build_joint_sliders()

    def sync_joint_sliders_from_robot(self):
        return self._sync_joint_sliders_from_robot()

    def reset_to_home_and_sync(self):
        return self._reset_to_home_and_sync()

    # ============== 具体实现（迁移自 MainWindow） ==============
    def _reset_to_home_and_sync(self):
        try:
            if self.main_window.arm_controller and self.main_window.arm_controller.is_initialized:
                self.main_window.arm_controller.reset_to_home_position()
                self._sync_joint_sliders_from_robot()
        except Exception as e:
            self.main_window.update_status(f"复位失败: {e}")

    def _build_joint_sliders(self):
        """根据当前机械臂创建关节滑块区。两列横向排列，尺寸适当缩小。"""
        if self.joint_frame is None:
            return
        # 清空旧控件
        for w in self.joint_frame.winfo_children():
            try:
                w.destroy()
            except Exception:
                pass
        self.joint_sliders = []
        self.joint_names = []

        if not self.main_window.arm_controller or not self.main_window.arm_controller.is_initialized:
            UIBuilder.create_label(self.joint_frame, "机器人未加载，初始化后显示关节滑块", 
                                 font_type="normal").pack(fill=tk.X)
            return

        try:
            self.joint_names = self.main_window.arm_controller.robot_loader.get_joint_names()
            limits = self.main_window.arm_controller.get_joint_limits()
            processed_limits = []
            for (lo, hi) in limits:
                if abs(lo) > 1e9 or abs(hi) > 1e9:
                    processed_limits.append((-3.14159, 3.14159))
                else:
                    processed_limits.append((float(lo), float(hi)))

            header = tk.Frame(self.joint_frame)
            header.pack(fill=tk.X, pady=(0, UIConstants.PADDING["small"]))
            UIBuilder.create_label(header, "拖动任意轴进行仿真（单位：度）", 
                                 font_type="normal", fg="#555").pack(side=tk.LEFT)

            # 两列网格
            grid = tk.Frame(self.joint_frame)
            grid.pack(fill=tk.BOTH, expand=True)
            grid.columnconfigure(0, weight=1)
            grid.columnconfigure(1, weight=1)

            current = self.main_window.arm_controller.get_current_joint_positions()
            for idx, name in enumerate(self.joint_names):
                lo, hi = processed_limits[idx]
                cell = tk.Frame(grid)
                r, c = divmod(idx, 2)
                cell.grid(row=r, column=c, sticky="ew", padx=4, pady=2)

                tk.Label(cell, text=f"{idx+1}. {name}", anchor="w").pack(fill=tk.X)
                var = tk.DoubleVar(value=float(np.degrees(current[idx])))
                scale = tk.Scale(
                    cell,
                    from_=float(np.degrees(lo)),
                    to=float(np.degrees(hi)),
                    resolution=0.1,
                    orient=tk.HORIZONTAL,
                    length=150,
                    variable=var,
                    showvalue=True,
                    command=lambda val, i=idx: self._on_joint_slider_change(i, float(val))
                )
                scale.bind("<ButtonPress-1>", lambda e, i=idx: self._on_joint_slider_press(i))
                scale.bind("<ButtonRelease-1>", lambda e, i=idx: self._on_joint_slider_release(i))
                scale.pack(fill=tk.X)
                self.joint_sliders.append((scale, var))

            btns = tk.Frame(self.joint_frame)
            btns.pack(fill=tk.X, pady=(UIConstants.PADDING["small"], 0))
            UIBuilder.create_button(btns, "回到初始位", self._reset_to_home_and_sync, 
                                  color_type="secondary", pack_side=tk.LEFT)
            UIBuilder.create_ttk_button(btns, "读取当前姿态", self._sync_joint_sliders_from_robot,
                                      pack_side=tk.LEFT)
        except Exception as e:
            ErrorHandler.show_error("加载关节信息失败", str(e))

    def _sync_joint_sliders_from_robot(self):
        """将滑块位置同步为当前机械臂关节位置。"""
        if not self.main_window.arm_controller or not self.main_window.arm_controller.is_initialized:
            return
        try:
            q = self.main_window.arm_controller.get_current_joint_positions()
            # 如果滑块数量不匹配，重建
            if len(self.joint_sliders) != len(q):
                self._build_joint_sliders()
                return
            for i, (scale, var) in enumerate(self.joint_sliders):
                var.set(float(np.degrees(q[i])))
        except Exception as e:
            self.main_window.update_status(f"同步关节状态失败: {e}")

    def _on_joint_slider_press(self, index: int):
        """滑块按下：暂时关闭末端拖拽。"""
        self.main_window._joint_dragging = True
        self._drag_mode_before_joint = self.main_window.drag_mode
        self.main_window.drag_mode = False

    def _on_joint_slider_release(self, index: int):
        """滑块释放：恢复末端拖拽状态。"""
        self.main_window._joint_dragging = False
        if hasattr(self, "_drag_mode_before_joint"):
            self.main_window.drag_mode = bool(self._drag_mode_before_joint)
            # 若恢复为拖拽模式，确保gizmo移动到当前EEF位置，避免错位
            if self.main_window.drag_mode:
                try:
                    self.main_window.sim_controller.ensure_gizmo()
                except Exception:
                    pass

    def _on_joint_slider_change(self, index: int, value: float):
        """滑动过程中实时下发关节目标，限制频率避免卡顿。"""
        if not self.main_window.arm_controller or not self.main_window.arm_controller.is_initialized:
            return
        # 节流（每30ms一次）
        now = time.time()
        if now - getattr(self, 'last_joint_slider_time', 0.0) < 0.03:
            return
        self.last_joint_slider_time = now
        try:
            # 收集所有滑块值按顺序写入
            targets = []
            for (scale, var) in self.joint_sliders:
                targets.append(float(np.radians(var.get())))
            self.main_window.arm_controller.set_joint_positions(targets)
        except Exception as e:
            self.main_window.update_status(f"设置关节失败: {e}")

# ============== 合并：SimController（原 sim_controls.py） ==============
class SimController:
    """仿真控制器，负责仿真运行、暂停、重置等功能"""
    
    def __init__(self, main_window):
        """
        初始化仿真控制器
        
        Args:
            main_window: MainWindow 实例，用于访问仿真组件和状态
        """
        self.main_window = main_window
    
    def start_simulation(self):
        """启动仿真循环"""
        if not self.main_window.simulation_running:
            # Enable drag mode each time simulation starts
            self.main_window.drag_mode = True
            self.ensure_gizmo()  # create or move gizmo to current EEF

            self.main_window.simulation_running = True
            self.main_window.sim_status.config(text="运行中", fg="green")
            self.main_window.start_btn.config(state=tk.DISABLED)
            self.main_window.pause_btn.config(state=tk.NORMAL)

            # Bind mouse drag events on root window
            self.bind_drag_events()

            # Start simulation thread
            self.main_window.simulation_thread = threading.Thread(target=self.simulation_loop, daemon=True)
            self.main_window.simulation_thread.start()

            self.main_window.update_status("仿真运行中（已启用末端拖拽）")
    
    def pause_simulation(self):
        """暂停仿真循环"""
        if self.main_window.simulation_running:
            self.main_window.simulation_running = False
            self.main_window.sim_status.config(text="已暂停", fg="orange")
            self.main_window.start_btn.config(state=tk.NORMAL)
            self.main_window.pause_btn.config(state=tk.DISABLED)
            
            # Unbind mouse drag events
            self.unbind_drag_events()
            
            self.main_window.update_status("仿真已暂停")
    
    def simulation_loop(self):
        """仿真主循环"""
        while self.main_window.simulation_running:
            try:
                if self.main_window.physics_client is not None:
                    p.stepSimulation(physicsClientId=self.main_window.physics_client)
                    
                    # Update drag control if enabled
                    if self.main_window.drag_mode:
                        self.update_drag_control()
                    
                    # Check and visualize collisions
                    if hasattr(self.main_window, '_check_and_visualize_collisions'):
                        self.main_window._check_and_visualize_collisions()
                    
                    time.sleep(1.0 / 240.0)  # 240 Hz simulation
            except Exception as e:
                self.main_window.update_status(f"仿真循环错误: {e}")
                break
    
    def reset_environment(self):
        """重置仿真环境到程序启动时的初始状态"""
        try:
            # 方案1：完全重置仿真（推荐用于机械臂切换后的重置）
            if hasattr(self.main_window, 'physics_client'):
                # 清除所有可视化元素
                if hasattr(self.main_window, '_clear_visualizations'):
                    self.main_window._clear_visualizations()
                
                # 重置仿真状态（这会清除所有物体，避免重复删除）
                p.resetSimulation(physicsClientId=self.main_window.physics_client)
                
                # 重新设置物理参数
                gravity = [0, 0, -9.81]
                timestep = 0.01
                if self.main_window.environment and hasattr(self.main_window.environment, 'simulation_config'):
                    gravity = self.main_window.environment.simulation_config.get('gravity', gravity)
                    timestep = self.main_window.environment.simulation_config.get('timestep', timestep)
                
                p.setGravity(gravity[0], gravity[1], gravity[2], physicsClientId=self.main_window.physics_client)
                p.setTimeStep(timestep, physicsClientId=self.main_window.physics_client)
                
                # 重新初始化环境（不需要cleanup，因为resetSimulation已经清除了所有物体）
                if self.main_window.environment:
                    # 重置环境对象的ID状态
                    self.main_window.environment.wall_id = None
                    self.main_window.environment.transport_object_id = None
                    self.main_window.environment.ground_plane_id = None
                    self.main_window.environment._wall_part_ids = []
                    self.main_window.environment.task_marker_ids = {}
                    
                    # 重新创建环境
                    self.main_window.environment.setup_environment()
                    self.main_window.update_status("环境已重置到初始状态")
                
                # 重新初始化机器人（不需要手动删除，因为resetSimulation已经清除）
                if self.main_window.arm_controller:
                    # 重置机器人加载器的ID状态
                    if hasattr(self.main_window.arm_controller, 'robot_loader') and self.main_window.arm_controller.robot_loader:
                        self.main_window.arm_controller.robot_loader.robot_id = None
                    
                    # 重新加载机器人
                    self.main_window.arm_controller._initialize_components()
                    # 重置到初始位置
                    self.main_window.arm_controller.reset_to_home_position()
                    
                    # 重新初始化路径规划组件（使用新的robot_id）
                    if hasattr(self.main_window, '_initialize_planning_components'):
                        self.main_window._initialize_planning_components()
                    
                    # 重新同步滑块
                    if hasattr(self.main_window, 'joint_controls') and self.main_window.joint_controls:
                        self.main_window.joint_controls.sync_joint_sliders_from_robot()
                    
                    self.main_window.update_status("机器人已重置到初始位置")
            else:
                # 方案2：渐进式重置（用于普通重置，不切换机械臂）
                # 首先重置环境
                if self.main_window.environment:
                    self.main_window.environment.reset_environment()
                    self.main_window.update_status("环境已重置到初始状态")
                
                # 然后重置机器人到初始位置
                if self.main_window.arm_controller and self.main_window.arm_controller.is_initialized:
                    self.main_window.arm_controller.reset_to_home_position()
                    
                    # 同步关节滑块到初始位置
                    if hasattr(self.main_window, 'joint_controls') and self.main_window.joint_controls:
                        self.main_window.joint_controls.sync_joint_sliders_from_robot()
                    
                    self.main_window.update_status("机器人已重置到初始位置")
                
                self.main_window.update_status("仿真环境已完全重置到初始状态")
                
        except Exception as e:
            self.main_window.update_status(f"重置失败: {e}")
    
    # ============== 拖拽控制功能 ==============
    def ensure_gizmo(self):
        """Create or move the EEF target gizmo to current EEF position; set drag plane to current Z."""
        # Get current EEF position
        if not self.main_window.arm_controller or not hasattr(self.main_window.arm_controller, 'robot_loader'):
            return
        link_state = p.getLinkState(
            self.main_window.arm_controller.robot_loader.robot_id,
            self.main_window.arm_controller.robot_loader.end_effector_index,
            physicsClientId=self.main_window.physics_client
        )
        pos = list(link_state[0])
        self.main_window.drag_plane_z = pos[2]

        # Create gizmo visual if needed
        if self.main_window.gizmo_visual is None:
            self.main_window.gizmo_visual = p.createVisualShape(
                p.GEOM_BOX,
                halfExtents=[0.03, 0.03, 0.03],
                rgbaColor=[0.1, 0.7, 1.0, 0.8],
                physicsClientId=self.main_window.physics_client
            )

        # Create or move multibody
        if self.main_window.gizmo_id is None:
            self.main_window.gizmo_id = p.createMultiBody(
                baseMass=0,
                baseVisualShapeIndex=self.main_window.gizmo_visual,
                basePosition=pos,
                physicsClientId=self.main_window.physics_client
            )
        else:
            p.resetBasePositionAndOrientation(
                self.main_window.gizmo_id,
                pos,
                [0, 0, 0, 1],
                physicsClientId=self.main_window.physics_client
            )

    def bind_drag_events(self):
        """Bind mouse events to enable dragging gizmo in XY plane."""
        try:
            self.main_window.root.bind("<Button-1>", self.on_mouse_down)
            self.main_window.root.bind("<B1-Motion>", self.on_mouse_move)
            self.main_window.root.bind("<ButtonRelease-1>", self.on_mouse_up)
        except Exception:
            pass

    def unbind_drag_events(self):
        """Unbind mouse drag events."""
        try:
            self.main_window.root.unbind("<Button-1>")
            self.main_window.root.unbind("<B1-Motion>")
            self.main_window.root.unbind("<ButtonRelease-1>")
        except Exception:
            pass

    def on_mouse_down(self, event):
        """Handle mouse down event for drag control."""
        if not self.main_window.drag_mode or self.main_window.gizmo_id is None:
            return
        self.main_window.mouse_dragging = True

    def on_mouse_move(self, event):
        """Handle mouse move event for drag control."""
        if not (self.main_window.drag_mode and self.main_window.mouse_dragging and self.main_window.gizmo_id is not None):
            return
        # Map screen to world XY at plane z = drag_plane_z
        world = self.screen_to_world_xy(event.x, event.y, self.main_window.drag_plane_z)
        if world is None:
            return
        target = [world[0], world[1], self.main_window.drag_plane_z]
        p.resetBasePositionAndOrientation(
            self.main_window.gizmo_id,
            target,
            [0, 0, 0, 1],
            physicsClientId=self.main_window.physics_client
        )

    def on_mouse_up(self, event):
        """Handle mouse up event for drag control."""
        self.main_window.mouse_dragging = False

    def screen_to_world_xy(self, x, y, z_plane):
        """Approximate screen-to-world by casting a ray and intersecting XY plane z=z_plane."""
        try:
            # Get current debug visualizer camera
            cam = p.getDebugVisualizerCamera(physicsClientId=self.main_window.physics_client)
            width, height = int(cam[0]), int(cam[1])
            view_mat = cam[2]
            proj_mat = cam[3]
            # Normalize screen coords to NDC [-1,1]
            nx = 2.0 * x / max(1, width) - 1.0
            ny = 1.0 - 2.0 * y / max(1, height)
            # Use computeViewMatrix/viewProj to build a ray by unprojecting two depths
            from pybullet_utils import bullet_client as bc  # fallback if available
        except Exception:
            pass

        # Fallback: use camera position and forward vector to sample a ray
        try:
            cam = p.getDebugVisualizerCamera(physicsClientId=self.main_window.physics_client)
            cam_pos = cam[11]
            cam_target = cam[12]
            fwd = [cam_target[0] - cam_pos[0], cam_target[1] - cam_pos[1], cam_target[2] - cam_pos[2]]
            # normalize
            import math
            norm = math.sqrt(fwd[0]**2 + fwd[1]**2 + fwd[2]**2) + 1e-9
            fwd = [fwd[0]/norm, fwd[1]/norm, fwd[2]/norm]
            # Cast a simple ray forward; not perfect but sufficient to move on XY plane
            ray_from = [cam_pos[0], cam_pos[1], cam_pos[2]]
            ray_to = [cam_pos[0] + fwd[0]*100, cam_pos[1] + fwd[1]*100, cam_pos[2] + fwd[2]*100]

            # Intersect with plane z=z_plane
            t = None
            denom = (ray_to[2] - ray_from[2])
            if abs(denom) > 1e-6:
                t = (z_plane - ray_from[2]) / denom
            if t is None or t <= 0:
                return None
            ix = ray_from[0] + (ray_to[0] - ray_from[0]) * t
            iy = ray_from[1] + (ray_to[1] - ray_from[1]) * t
            iz = z_plane
            return [ix, iy, iz]
        except Exception:
            return None

    def update_drag_control(self):
        """Read gizmo target, run IK, and command robot joints."""
        try:
            if self.main_window.gizmo_id is None:
                return
            state = p.getBasePositionAndOrientation(self.main_window.gizmo_id, physicsClientId=self.main_window.physics_client)
            target_pos = list(state[0])

            # Keep orientation as current EEF orientation
            link_state = p.getLinkState(
                self.main_window.arm_controller.robot_loader.robot_id,
                self.main_window.arm_controller.robot_loader.end_effector_index,
                physicsClientId=self.main_window.physics_client
            )
            current_orient = list(link_state[1])

            sol = self.main_window.arm_controller.inverse_kinematics(target_pos, None, None)
            if sol is None:
                return
            # Command joints in position control
            self.main_window.arm_controller.set_joint_positions(sol)
        except Exception:
            pass