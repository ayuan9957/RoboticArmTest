import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import json
import os
import math
import tempfile
import time
import re
import xml.etree.ElementTree as ET
from datetime import datetime
from .ui_utils import UIConstants, UIBuilder, ErrorHandler

# ================= Helpers（就地精简：通用函数集中） =================
def _fix_drive_prefix(path: str) -> str:
    """修正可能出现的 'C:\\d:' 前缀问题，并标准化斜杠"""
    if not isinstance(path, str):
        return path
    p = path.replace("C:\\\\d:", "d:").replace("C:/d:", "d:")
    return p

def _rpy_to_quat(rpy):
    """将 [roll, pitch, yaw] 转为 pybullet 四元数 [x,y,z,w]"""
    try:
        import math
        r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
        cr, sr = math.cos(r/2), math.sin(r/2)
        cp, sp = math.cos(p/2), math.sin(p/2)
        cy, sy = math.cos(y/2), math.sin(y/2)
        qx = sr*cp*cy - cr*sp*sy
        qy = cr*sp*cy + sr*cp*sy
        qz = cr*cp*sy - sr*sp*cy
        qw = cr*cp*cy + sr*sp*sy
        return [qx, qy, qz, qw]
    except Exception:
        return [0,0,0,1]

def _ensure_list_len(seq, n, fill):
    """确保列表长度为 n，不足用 fill 追加"""
    lst = list(seq or [])
    while len(lst) < n:
        lst.append(fill)
    return lst[:n]

def _tv_items(tv):
    """安全获取 Treeview 子项列表"""
    try:
        return list(tv.get_children()) if tv is not None else []
    except Exception:
        return []

def _tv_safe_item(tv, iid):
    """安全读取 Treeview 某项"""
    try:
        return tv.item(iid) if tv is not None else {"values": ()}
    except Exception:
        return {"values": ()}


class AssemblyConfigGUI:
    """装配配置GUI模块 - 对应realtime_dual_gui.py的create_combined_assembly_config_tab功能"""
    
    def __init__(self, parent, main_framework):
        """初始化装配配置GUI
        
        Args:
            parent: 父容器（通常是notebook）
            main_framework: 主框架实例
        """
        self.parent = parent
        self.main_framework = main_framework
        self.p = main_framework.p
        
        # 创建主框架
        self.frame = ttk.Frame(parent)
        
        # 装配参数变量
        self.init_variables()
        
        # 创建GUI组件
        self.create_widgets()
        
        # 兜底：确保存在可用的 PyBullet 会话与 scene_objects，先跑通流程
        try:
            self._ensure_pybullet_session()
        except Exception:
            pass
        # 缓存 pybullet 模块对象占位
        if not hasattr(self, "_pybullet_mod"):
            self._pybullet_mod = None
    
    def init_variables(self):
        """初始化装配参数变量"""
        # 基本配置
        self.assembly_name_var = tk.StringVar(value="custom_robot")
        self.assembly_dof_var = tk.IntVar(value=6)
        
        # 关节完整数据存储（对应realtime_dual_gui的joint_full_data）
        self.joint_full_data = {}
        # 占位初始化以通过类型检查器
        self.joint_params_tree = None  # 将在 create_joint_params_table 中赋值
        # 机械臂配置UI变量占位（将在 create_robot_config_section 中赋值）
        self.robot_model_path_var = None
        self.base_pos_x = None
        self.base_pos_y = None
        self.base_pos_z = None
        self.base_r = None
        self.base_p = None
        self.base_y = None
        
        # 初始化默认关节参数
        self._combined_reset_rows()
    
    def _combined_reset_rows(self):
        """重置关节参数为默认值（对应realtime_dual_gui的_combined_reset_rows方法）"""
        dof = self.assembly_dof_var.get()
        self.joint_full_data = {}
        
        # 清空现有项目（Tree 未创建时跳过）
        if hasattr(self, 'joint_params_tree') and self.joint_params_tree is not None:
            for item in self.joint_params_tree.get_children():
                self.joint_params_tree.delete(item)
        
        # 首先添加底座关节（编号为0，不计入自由度）
        base_item_id = "joint_base"
        base_full_data = (
            '0',                # idx (底座编号为0)
            'base',             # joint_type (底座类型)
            '0 0 0',           # origin_xyz
            '0 0 0',           # origin_rpy
            'Z',               # axis
            '0',               # lower (底座固定)
            '0',               # upper (底座固定)
            '0',               # effort (底座无力矩)
            '0',               # velocity (底座无速度)
            '0',               # init
            'cylinder',        # geom (底座用圆柱体)
            '0.08 0.08 0.05',  # geom_param (底座尺寸)
            '',                # mesh
            '1 1 1',           # mesh_scale
            '5.0'              # mass (底座质量较大)
        )
        self.joint_full_data[base_item_id] = base_full_data
        
        # 将底座关节添加到表格显示（Tree 未创建时跳过）
        if hasattr(self, 'joint_params_tree') and self.joint_params_tree is not None:
            base_display_vals = (
                base_full_data[0],   # idx (0)
                base_full_data[1],   # joint_type (base)
                base_full_data[4],   # axis
                base_full_data[5],   # lower
                base_full_data[6],   # upper
                base_full_data[7],   # effort
                base_full_data[8],   # velocity
                base_full_data[14]   # mass
            )
            self.joint_params_tree.insert('', 'end', iid=base_item_id, values=base_display_vals)
        
        # 添加默认关节参数（从1开始编号）
        for i in range(dof):
            item_id = f"joint_{i+1}"
            # 完整数据格式：idx,joint_type,origin_xyz,origin_rpy,axis,lower,upper,effort,velocity,init,geom,geom_param,mesh,mesh_scale,mass
            full_data = (
                str(i+1),           # idx (从1开始)
                'revolute',         # joint_type
                '0 0 0',           # origin_xyz
                '0 0 0',           # origin_rpy
                'Z',               # axis
                '-179',            # lower (度)
                '179',             # upper (度)
                '300',             # effort
                '2.0',             # velocity
                '0',               # init
                'box',             # geom
                '0.06 0.06 0.10',  # geom_param
                '',                # mesh
                '1 1 1',           # mesh_scale
                '3.0'              # mass
            )
            self.joint_full_data[item_id] = full_data
            
            # 显示数据格式（Tree 未创建时跳过插入，稍后由 create_joint_params_table 首次渲染）
            if hasattr(self, 'joint_params_tree') and self.joint_params_tree is not None:
                display_vals = (
                    full_data[0],   # idx
                    full_data[1],   # joint_type
                    full_data[4],   # axis
                    full_data[5],   # lower
                    full_data[6],   # upper
                    full_data[7],   # effort
                    full_data[8],   # velocity
                    full_data[14]   # mass
                )
                self.joint_params_tree.insert('', 'end', iid=item_id, values=display_vals)
    
    def create_widgets(self):
        """创建GUI组件 - 装配与配置单页"""
        # 基本配置组
        basic_group = ttk.LabelFrame(self.frame, text="基本配置", padding=10)
        basic_group.pack(fill=tk.X, padx=10, pady=5)
        
        # 装配名称和自由度
        ttk.Label(basic_group, text="名称:").grid(row=0, column=0, sticky=tk.W, pady=2)
        ttk.Entry(basic_group, textvariable=self.assembly_name_var, width=15).grid(
            row=0, column=1, sticky=tk.W, padx=(5, 20), pady=2)
        
        ttk.Label(basic_group, text="自由度(1-10):").grid(row=0, column=2, sticky=tk.W, pady=2)
        dof_spinbox = ttk.Spinbox(basic_group, from_=1, to=10, textvariable=self.assembly_dof_var,
                                 width=8, command=self.on_dof_changed)
        dof_spinbox.grid(row=0, column=3, sticky=tk.W, padx=(5, 0), pady=2)

        # 机械臂配置分区（新增）
        self.create_robot_config_section(self.frame)
        
        # 底座信息显示
        base_group = ttk.LabelFrame(self.frame, text="底座 (base_link) - 固定不动", padding=10)
        base_group.pack(fill=tk.X, padx=10, pady=5)
        
        # 动态显示自由度统计信息
        self.dof_info_label = ttk.Label(base_group, text="包含 0 个可动关节，每个关节支持双击编辑", 
                                       foreground="blue")
        self.dof_info_label.pack(anchor=tk.W)
        
        # 更新自由度信息
        self.update_dof_info()
        
        # 关节参数表格（支持双击编辑）
        params_group = ttk.LabelFrame(self.frame, text="每轴参数 (双击编辑)", padding=10)
        params_group.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)
        
        self.create_joint_params_table(params_group)
        
        # 操作按钮
        btn_frame = ttk.Frame(self.frame)
        btn_frame.pack(fill=tk.X, padx=10, pady=5)
        
        ttk.Button(btn_frame, text="生成URDF并加载", command=self._combined_generate_and_load).pack(side=tk.LEFT, padx=5)
        ttk.Button(btn_frame, text="保存URDF", command=self.save_urdf_to_file).pack(side=tk.LEFT, padx=5)
        
        # 每轴控制模块已删除
    
    def create_joint_params_table(self, parent):
        """创建关节参数表格（对应realtime_dual_gui的joint_params_tree）"""
        # 创建Treeview - 仅显示每轴关键参数
        columns = ("轴", "关节", "轴向", "下限(°)", "上限(°)", "力", "速", "质量")
        self.joint_params_tree = ttk.Treeview(parent, columns=columns, show='headings', height=10)
        
        # 设置列标题和宽度
        widths = [30, 60, 40, 50, 50, 50, 50, 50]
        for i, col in enumerate(columns):
            self.joint_params_tree.heading(col, text=col)
            self.joint_params_tree.column(col, width=widths[i], anchor=tk.CENTER)
        
        # 添加滚动条
        scrollbar = ttk.Scrollbar(parent, orient=tk.VERTICAL, command=self.joint_params_tree.yview)
        self.joint_params_tree.configure(yscrollcommand=scrollbar.set)
        
        # 布局
        self.joint_params_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        
        # 绑定双击事件
        self.joint_params_tree.bind('<Double-1>', self._combined_edit_row)
        
        # 初始化数据
        self._combined_reset_rows()
    
    def on_dof_changed(self):
        """自由度改变时的回调"""
        self._combined_reset_rows()
        self.update_dof_info()
    
    def update_dof_info(self):
        """更新自由度统计信息，排除底座类型"""
        if not hasattr(self, 'dof_info_label'):
            return
            
        # 统计可动关节数量（排除base类型）
        movable_joints = 0
        base_joints = 0
        
        for item_id in self.joint_full_data:
            joint_data = self.joint_full_data[item_id]
            joint_type = joint_data[1] if len(joint_data) > 1 else 'revolute'
            
            if joint_type == 'base':
                base_joints += 1
            elif joint_type in ['revolute', 'prismatic']:
                movable_joints += 1
        
        # 更新显示文本
        if base_joints > 0:
            info_text = f"包含 {movable_joints} 个可动关节，{base_joints} 个底座，每个关节支持双击编辑"
        else:
            info_text = f"包含 {movable_joints} 个可动关节，每个关节支持双击编辑"
            
        self.dof_info_label.config(text=info_text)
    
    def _combined_edit_row(self, event):
        """编辑关节参数（对应realtime_dual_gui的_combined_edit_row方法）"""
        selection = self.joint_params_tree.selection()
        if not selection:
            return
        
        item_id = selection[0]
        if item_id not in self.joint_full_data:
            return
        
        full_vals = list(self.joint_full_data[item_id])
        
        # 创建编辑对话框
        win = tk.Toplevel(self.frame)
        win.title("编辑关节参数")
        win.geometry("330x485")
        # 绑定到顶层窗口，避免类型不匹配
        try:
            win.transient(self.frame.winfo_toplevel())
        except Exception:
            pass
        win.grab_set()
        win.resizable(True, True)
        
        # 创建主容器框架
        main_frame = ttk.Frame(win)
        main_frame.pack(fill="both", expand=True, padx=10, pady=10)
        
        # 创建滚动框架容器
        scroll_container = ttk.Frame(main_frame)
        scroll_container.pack(fill="both", expand=True)
        
        # 创建滚动框架
        canvas = tk.Canvas(scroll_container)
        scrollbar = ttk.Scrollbar(scroll_container, orient="vertical", command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)
        
        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )
        
        canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        
        # 解析原点XYZ和RPY
        origin_xyz = (full_vals[2] or '0 0 0').split()
        while len(origin_xyz) < 3:
            origin_xyz.append('0')
        
        origin_rpy = (full_vals[3] or '0 0 0').split()
        while len(origin_rpy) < 3:
            origin_rpy.append('0')
        
        # 解析网格缩放
        mesh_scale = (full_vals[13] or '1 1 1').split()
        while len(mesh_scale) < 3:
            mesh_scale.append('1')
        
        vars_list = []
        row_idx = 0
        
        # 编号
        ttk.Label(scrollable_frame, text="编号:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_idx = tk.IntVar(value=int(full_vals[0]))
        ttk.Spinbox(scrollable_frame, textvariable=var_idx, from_=1, to=20, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((0, var_idx))
        row_idx += 1
        
        # 关节类型
        ttk.Label(scrollable_frame, text="关节类型:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_type = tk.StringVar(value=full_vals[1])
        ttk.Combobox(scrollable_frame, textvariable=var_type, values=['revolute', 'prismatic', 'fixed', 'base'], state="readonly", width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((1, var_type))
        row_idx += 1
        
        # 原点XYZ - 平行排列
        xyz_frame = ttk.Frame(scrollable_frame)
        xyz_frame.grid(row=row_idx, column=0, columnspan=2, sticky=tk.W, padx=5, pady=2)
        
        ttk.Label(xyz_frame, text="X:").grid(row=0, column=0, sticky=tk.W, padx=(0,2))
        var_origin_x = tk.DoubleVar(value=float(origin_xyz[0]))
        ttk.Entry(xyz_frame, textvariable=var_origin_x, width=8).grid(row=0, column=1, sticky=tk.W, padx=(0,8))
        
        ttk.Label(xyz_frame, text="Y:").grid(row=0, column=2, sticky=tk.W, padx=(0,2))
        var_origin_y = tk.DoubleVar(value=float(origin_xyz[1]))
        ttk.Entry(xyz_frame, textvariable=var_origin_y, width=8).grid(row=0, column=3, sticky=tk.W, padx=(0,8))
        
        ttk.Label(xyz_frame, text="Z:").grid(row=0, column=4, sticky=tk.W, padx=(0,2))
        var_origin_z = tk.DoubleVar(value=float(origin_xyz[2]))
        ttk.Entry(xyz_frame, textvariable=var_origin_z, width=8).grid(row=0, column=5, sticky=tk.W)
        
        row_idx += 1
        
        # 原点RPY - 平行排列
        rpy_frame = ttk.Frame(scrollable_frame)
        rpy_frame.grid(row=row_idx, column=0, columnspan=2, sticky=tk.W, padx=5, pady=2)
        
        ttk.Label(rpy_frame, text="横滚:").grid(row=0, column=0, sticky=tk.W, padx=(0,2))
        var_rpy_r = tk.DoubleVar(value=float(origin_rpy[0]))
        ttk.Entry(rpy_frame, textvariable=var_rpy_r, width=8).grid(row=0, column=1, sticky=tk.W, padx=(0,8))
        
        ttk.Label(rpy_frame, text="俯仰:").grid(row=0, column=2, sticky=tk.W, padx=(0,2))
        var_rpy_p = tk.DoubleVar(value=float(origin_rpy[1]))
        ttk.Entry(rpy_frame, textvariable=var_rpy_p, width=8).grid(row=0, column=3, sticky=tk.W, padx=(0,8))
        
        ttk.Label(rpy_frame, text="偏航:").grid(row=0, column=4, sticky=tk.W, padx=(0,2))
        var_rpy_y = tk.DoubleVar(value=float(origin_rpy[2]))
        ttk.Entry(rpy_frame, textvariable=var_rpy_y, width=8).grid(row=0, column=5, sticky=tk.W)
        
        row_idx += 1
        
        # 轴向
        ttk.Label(scrollable_frame, text="轴向:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_axis = tk.StringVar(value=full_vals[4])
        ttk.Combobox(scrollable_frame, textvariable=var_axis, values=['X', 'Y', 'Z'], state="readonly", width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((4, var_axis))
        row_idx += 1
        
        # 上下限 - 平行排列
        limit_frame = ttk.Frame(scrollable_frame)
        limit_frame.grid(row=row_idx, column=0, columnspan=2, sticky=tk.W, padx=5, pady=2)
        
        ttk.Label(limit_frame, text="下限(°):").grid(row=0, column=0, sticky=tk.W, padx=(0,5))
        var_lower = tk.DoubleVar(value=float(full_vals[5]))
        ttk.Entry(limit_frame, textvariable=var_lower, width=10).grid(row=0, column=1, sticky=tk.W, padx=(0,10))
        
        ttk.Label(limit_frame, text="上限(°):").grid(row=0, column=2, sticky=tk.W, padx=(0,5))
        var_upper = tk.DoubleVar(value=float(full_vals[6]))
        ttk.Entry(limit_frame, textvariable=var_upper, width=10).grid(row=0, column=3, sticky=tk.W)
        
        vars_list.append((5, var_lower))
        vars_list.append((6, var_upper))
        row_idx += 1
        
        # 力矩
        ttk.Label(scrollable_frame, text="力矩:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_effort = tk.DoubleVar(value=float(full_vals[7]))
        ttk.Entry(scrollable_frame, textvariable=var_effort, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((7, var_effort))
        row_idx += 1
        
        # 速度
        ttk.Label(scrollable_frame, text="速度:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_velocity = tk.DoubleVar(value=float(full_vals[8]))
        ttk.Entry(scrollable_frame, textvariable=var_velocity, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((8, var_velocity))
        row_idx += 1
        
        # 初值
        ttk.Label(scrollable_frame, text="初值:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_init = tk.DoubleVar(value=float(full_vals[9]))
        ttk.Entry(scrollable_frame, textvariable=var_init, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((9, var_init))
        row_idx += 1
        
        # 几何
        ttk.Label(scrollable_frame, text="几何:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_geom = tk.StringVar(value=full_vals[10])
        ttk.Combobox(scrollable_frame, textvariable=var_geom, values=['box', 'cylinder', 'sphere', 'mesh'], state="readonly", width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((10, var_geom))
        row_idx += 1
        
        # 几何参数
        ttk.Label(scrollable_frame, text="几何参数:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_geom_param = tk.StringVar(value=full_vals[11])
        ttk.Entry(scrollable_frame, textvariable=var_geom_param, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((11, var_geom_param))
        row_idx += 1
        
        # 网格文件 - 只显示路径，添加选择按钮
        mesh_frame = ttk.Frame(scrollable_frame)
        mesh_frame.grid(row=row_idx, column=0, columnspan=2, sticky=tk.W+tk.E, padx=5, pady=2)
        
        ttk.Label(mesh_frame, text="网格文件:").grid(row=0, column=0, sticky=tk.W)
        var_mesh = tk.StringVar(value=full_vals[12])
        mesh_entry = ttk.Entry(mesh_frame, textvariable=var_mesh, width=20)
        mesh_entry.grid(row=0, column=1, sticky=tk.W+tk.E, padx=(5,5))
        
        def browse_mesh():
            filename = filedialog.askopenfilename(
                title="选择网格文件",
                filetypes=[("STL文件", "*.stl"), ("OBJ文件", "*.obj"), ("所有文件", "*.*")]
            )
            if filename:
                var_mesh.set(filename)
        
        ttk.Button(mesh_frame, text="浏览", command=browse_mesh).grid(row=0, column=2, padx=(0,0))
        mesh_frame.columnconfigure(1, weight=1)
        
        vars_list.append((12, var_mesh))
        row_idx += 1
        
        # 网格缩放 - 分别配置X、Y、Z
        ttk.Label(scrollable_frame, text="网格缩放X:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_scale_x = tk.DoubleVar(value=float(mesh_scale[0]))
        ttk.Entry(scrollable_frame, textvariable=var_scale_x, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        row_idx += 1
        
        ttk.Label(scrollable_frame, text="网格缩放Y:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_scale_y = tk.DoubleVar(value=float(mesh_scale[1]))
        ttk.Entry(scrollable_frame, textvariable=var_scale_y, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        row_idx += 1
        
        ttk.Label(scrollable_frame, text="网格缩放Z:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_scale_z = tk.DoubleVar(value=float(mesh_scale[2]))
        ttk.Entry(scrollable_frame, textvariable=var_scale_z, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        row_idx += 1
        
        # 质量
        ttk.Label(scrollable_frame, text="质量:").grid(row=row_idx, column=0, sticky=tk.W, padx=5, pady=2)
        var_mass = tk.DoubleVar(value=float(full_vals[14]))
        ttk.Entry(scrollable_frame, textvariable=var_mass, width=15).grid(row=row_idx, column=1, sticky=tk.W, padx=5, pady=2)
        vars_list.append((14, var_mass))
        row_idx += 1
        
        # 按钮框架
        btn_frame = ttk.Frame(main_frame)
        btn_frame.pack(side="bottom", fill="x", pady=(10, 0))
        
        def ok():
            # 更新完整数据
            new_vals = list(full_vals)
            
            # 更新基本参数
            for idx, var in vars_list:
                new_vals[idx] = str(var.get())
            
            # 重新组合原点XYZ
            new_vals[2] = f"{var_origin_x.get()} {var_origin_y.get()} {var_origin_z.get()}"
            
            # 重新组合原点RPY
            new_vals[3] = f"{var_rpy_r.get()} {var_rpy_p.get()} {var_rpy_y.get()}"
            
            # 重新组合网格缩放
            new_vals[13] = f"{var_scale_x.get()} {var_scale_y.get()} {var_scale_z.get()}"
            
            self.joint_full_data[item_id] = tuple(new_vals)
            
            # 更新显示数据
            display_vals = (
                new_vals[0],   # idx
                new_vals[1],   # joint_type
                new_vals[4],   # axis
                new_vals[5],   # lower
                new_vals[6],   # upper
                new_vals[7],   # effort
                new_vals[8],   # velocity
                new_vals[14]   # mass
            )
            self.joint_params_tree.item(item_id, values=display_vals)
            
            # 更新自由度统计信息
            self.update_dof_info()
            
            win.destroy()
        
        def cancel():
            win.destroy()
        
        ttk.Button(btn_frame, text="确定", command=ok).pack(side=tk.LEFT, padx=(0,10))
        ttk.Button(btn_frame, text="取消", command=cancel).pack(side=tk.LEFT)
    
    def _ensure_pybullet_session(self):
        """若未注入 p，则自动连接 GUI 会话并准备 scene_objects 与地面"""
        try:
            # 缓存模块对象，避免重复 import
            if self._pybullet_mod is None:
                import pybullet as _p
                self._pybullet_mod = _p
            _p = self._pybullet_mod

            # 未连接则尝试连接 GUI
            try:
                if getattr(self, "p", None) is None:
                    _p.connect(_p.GUI)
            except Exception:
                _p.connect(_p.GUI)

            # 写回统一句柄
            self.p = _p
            try:
                setattr(self.main_framework, "p", _p)
            except Exception:
                pass

            # 设置搜索路径
            try:
                import pybullet_data
                _p.setAdditionalSearchPath(pybullet_data.getDataPath())
            except Exception:
                pass

            # scene_objects 兜底
            if not hasattr(self.main_framework, "scene_objects") or not isinstance(self.main_framework.scene_objects, dict):
                self.main_framework.scene_objects = {}

            # 初次使用时确保地面存在
            self._ensure_plane_if_needed()
        except Exception:
            # 兜底失败也不阻塞 UI，功能按钮点击时还会再次尝试
            pass

    def _pb(self):
        """返回已连接的 pybullet 模块实例；必要时自动建立会话"""
        self._ensure_pybullet_session()
        return self._pybullet_mod or getattr(self, "p", None)

    def _ensure_plane_if_needed(self):
        """首次使用时加载地面 plane，避免空场景"""
        try:
            if self.main_framework.scene_objects.get("plane") is None:
                # 尝试用默认 plane.urdf
                plane_id = self.p.loadURDF("plane.urdf", [0,0,0], [0,0,0,1], useFixedBase=True)
                self.main_framework.scene_objects["plane"] = plane_id
        except Exception:
            pass

    def _combined_generate_and_load(self):
        """生成URDF并加载（对应realtime_dual_gui的_combined_generate_and_load方法）"""
        # 确保有可用的 PyBullet 会话
        self._ensure_pybullet_session()
        # 获取完整数据用于URDF生成
        rows = []
        for item_id in self.joint_params_tree.get_children():
            if item_id in self.joint_full_data:
                rows.append(self.joint_full_data[item_id])
            else:
                # 如果没有完整数据，从显示数据构建
                display_vals = self.joint_params_tree.item(item_id, 'values')
                full_data = (
                    display_vals[0],  # idx
                    display_vals[1],  # joint_type
                    '0 0 0',          # origin_xyz
                    '0 0 0',          # origin_rpy
                    display_vals[2],  # axis
                    display_vals[3],  # lower
                    display_vals[4],  # upper
                    display_vals[5],  # effort
                    display_vals[6],  # velocity
                    '0',              # init
                    'box',            # geom
                    '0.06 0.06 0.10', # geom_param
                    '',               # mesh
                    '1 1 1',          # mesh_scale
                    display_vals[7]   # mass
                )
                rows.append(full_data)
        
        # 生成URDF文件
        tmp = os.path.join(tempfile.gettempdir(), 'generated_urdf_pybullet')
        os.makedirs(tmp, exist_ok=True)
        safe = re.sub(r'[^A-Za-z0-9_-]','_', self.assembly_name_var.get() or 'custom_arm')
        timestamp = str(int(time.time() * 1000))  # 毫秒时间戳
        path = os.path.join(tmp, f"{safe}_{timestamp}.urdf")
        
        # 生成URDF
        urdf = self._combined_build_urdf(rows, tmp)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(urdf)
        
        if hasattr(self.main_framework, 'log_message'):
            self.main_framework.log_message(f"URDF已生成: {path}")
        
        # 基座位姿：若界面存在输入控件则读取，否则回退为默认值
        try:
            base_pos = [float(self.base_pos_x.get()), float(self.base_pos_y.get()), float(self.base_pos_z.get())] if hasattr(self, 'base_pos_x') else [0, 0, 0]
            rpy = [float(self.base_r.get()), float(self.base_p.get()), float(self.base_y.get())] if hasattr(self, 'base_r') else [0, 0, 0]
        except Exception:
            base_pos, rpy = [0, 0, 0], [0, 0, 0]
        base_orn = _rpy_to_quat(rpy)
        if hasattr(self.main_framework, 'log_message'):
            self.main_framework.log_message(f"基座位置: {base_pos}, 姿态(RPY): {rpy}")
        
        try:
            # 优先：通过主框架主流程加载，避免重复加载两份机器人
            apply_cb = getattr(self.main_framework, 'apply_config', None)
            if callable(apply_cb):
                try:
                    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
                    cfg_path = os.path.join(project_root, "config.json")
                    cfg = {}
                    try:
                        with open(cfg_path, "r", encoding="utf-8") as f:
                            cfg = json.load(f) or {}
                    except Exception:
                        cfg = {}

                    robot = cfg.get("robot", {})
                    robot["model_path"] = path
                    robot["base_position"] = base_pos
                    robot["base_orientation"] = rpy
                    cfg["robot"] = robot

                    # 在调用主流程前，若当前会话中已有机器人，先移除，避免重复
                    try:
                        if hasattr(self.main_framework, 'scene_objects') and self.main_framework.scene_objects.get('robot'):
                            self._pb().removeBody(self.main_framework.scene_objects['robot'])
                            self.main_framework.scene_objects['robot'] = None
                    except Exception:
                        pass

                    apply_cb(cfg)
                    if hasattr(self.main_framework, 'log_message'):
                        self.main_framework.log_message(f"已应用配置并通过主流程加载模型")
                    ErrorHandler.show_info("成功", "URDF生成成功，已通过主流程加载")
                    return
                except Exception as ee:
                    if hasattr(self.main_framework, 'log_message'):
                        self.main_framework.log_message(f"主流程加载失败，回退直连: {ee}")

            # 回退：直接在当前 PyBullet 会话中加载 URDF
            if hasattr(self.main_framework, 'scene_objects') and self.main_framework.scene_objects.get('robot'):
                self._pb().removeBody(self.main_framework.scene_objects['robot'])
                self.main_framework.scene_objects['robot'] = None

            robot_id = self._pb().loadURDF(path, base_pos, base_orn, useFixedBase=True)
            if hasattr(self.main_framework, 'scene_objects'):
                self.main_framework.scene_objects['robot'] = robot_id

            if hasattr(self.main_framework, 'log_message'):
                self.main_framework.log_message(f"自定义URDF模型已加载")
                num = self._pb().getNumJoints(robot_id)
                self.main_framework.log_message(f"检测到 {num} 个关节")

            ErrorHandler.show_info("成功", "URDF生成并加载成功")
        except Exception as e:
            error_msg = f"加载模型失败:\n{path}\n{str(e)}"
            if hasattr(self.main_framework, 'log_message'):
                self.main_framework.log_message(f"{error_msg}")
            ErrorHandler.show_error("错误", error_msg)
    
    def _combined_build_urdf(self, rows, urdf_dir=None):
        """构建URDF内容（对应realtime_dual_gui的_combined_build_urdf方法）"""
        def axis_vec(ax):
            ax = (ax or 'Z').upper()
            return dict(X='1 0 0', Y='0 1 0', Z='0 0 1').get(ax, '0 0 1')
        
        # 构建完整的URDF，包含材质定义和注释
        out = ["<?xml version=\"1.0\"?>\n"]
        out.append("<!--\n")
        out.append("=============================================================================\n")
        out.append("Robot URDF Configuration File - Generated by Assembly Config Tool\n")
        out.append("=============================================================================\n")
        out.append("-->\n")
        out.append("<robot name=\"custom_robot\">\n\n")
        
        # 添加材质定义
        out.append("  <!-- Material Definitions -->\n")
        out.append("  <material name=\"orange\">\n")
        out.append("    <color rgba=\"1.0 0.5 0.0 1.0\"/>\n")
        out.append("  </material>\n\n")
        out.append("  <material name=\"blue\">\n")
        out.append("    <color rgba=\"0.0 0.5 1.0 1.0\"/>\n")
        out.append("  </material>\n\n")
        
        # 检查是否已有底座关节
        has_base_joint = any(vals[1] == 'base' for vals in rows)
        
        if not has_base_joint:
            # 如果没有底座关节，创建基座链接
            out.append("  <!-- Base Link -->\n")
            out.append("  <link name=\"base_link\"/>\n\n")
            prev = 'base_link'
        else:
            # 如果有底座关节，第一个链接就是基座
            prev = None
        
        for i, vals in enumerate(rows):
            # idx,joint_type,origin_xyz,origin_rpy,axis,lower,upper,effort,velocity,init,geom,geom_param,mesh,mesh_scale,mass
            _, jt, ox, orpy, axis, lower, upper, effort, vel, init, geom, gparam, mesh, mscale, mass = vals
            
            # 处理底座关节的特殊情况
            if jt == 'base':
                # 底座关节：创建base_link
                out.append("  <!-- Base Link -->\n")
                out.append("  <link name=\"base_link\">\n")
                
                vis = self._combined_build_visual_xml(geom, gparam, mesh, mscale, urdf_dir)
                
                # 视觉外观
                out.append("    <visual>\n")
                out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
                out.append(f"      <geometry>{vis}</geometry>\n")
                out.append("      <material name=\"orange\"/>\n")
                out.append("    </visual>\n\n")
                
                # 碰撞检测
                out.append("    <collision>\n")
                out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
                out.append(f"      <geometry>{vis}</geometry>\n")
                out.append("    </collision>\n\n")
                
                # 物理属性
                try:
                    m = float(mass or 1.0)
                except:
                    m = 1.0
                inertia_val = max(0.001, m * 0.01)
                out.append("    <inertial>\n")
                out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
                out.append(f"      <mass value=\"{m}\"/>\n")
                out.append(f"      <inertia ixx=\"{inertia_val:.3f}\" ixy=\"0.0\" ixz=\"0.0\" iyy=\"{inertia_val:.3f}\" iyz=\"0.0\" izz=\"{inertia_val:.3f}\"/>\n")
                out.append("    </inertial>\n")
                out.append("  </link>\n\n")
                
                prev = 'base_link'
                continue
            
            # 普通关节：创建link和joint
            link = f'link{i}' if has_base_joint else f'link{i+1}'
            vis = self._combined_build_visual_xml(geom, gparam, mesh, mscale, urdf_dir)
            
            # 添加链接注释
            link_num = i if has_base_joint else i+1
            out.append(f"  <!-- Link{link_num} -->\n")
            out.append(f"  <link name=\"{link}\">\n")
            
            # 视觉外观
            out.append("    <visual>\n")
            out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
            out.append(f"      <geometry>{vis}</geometry>\n")
            # 根据关节索引交替使用材质
            material = "orange" if i % 2 == 0 else "blue"
            out.append(f"      <material name=\"{material}\"/>\n")
            out.append("    </visual>\n\n")
            
            # 碰撞检测
            out.append("    <collision>\n")
            out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
            out.append(f"      <geometry>{vis}</geometry>\n")
            out.append("    </collision>\n\n")
            
            # 物理属性
            try:
                m = float(mass or 1.0)
            except:
                m = 1.0
            # 根据质量计算合理的惯性值
            inertia_val = max(0.001, m * 0.01)
            out.append("    <inertial>\n")
            out.append(f"      <origin xyz=\"0 0 0\" rpy=\"0 0 0\"/>\n")
            out.append(f"      <mass value=\"{m}\"/>\n")
            out.append(f"      <inertia ixx=\"{inertia_val:.3f}\" ixy=\"0.0\" ixz=\"0.0\" iyy=\"{inertia_val:.3f}\" iyz=\"0.0\" izz=\"{inertia_val:.3f}\"/>\n")
            out.append("    </inertial>\n")
            out.append("  </link>\n\n")
            
            jt = (jt or 'revolute').lower()
            if jt not in ('revolute','prismatic','fixed'): 
                jt = 'revolute'
            
            # 添加关节注释
            joint_num = i if has_base_joint else i+1
            out.append(f"  <!-- Joint{joint_num} - {jt} type -->\n")
            out.append(f"  <joint name=\"joint{joint_num}\" type=\"{jt}\">\n")
            out.append(f"    <parent link=\"{prev}\"/>\n")
            out.append(f"    <child link=\"{link}\"/>\n")
            out.append(f"    <origin xyz=\"{ox or '0 0 0'}\" rpy=\"{orpy or '0 0 0'}\"/>\n")
            
            if jt != 'fixed':
                out.append(f"    <axis xyz=\"{axis_vec(axis)}\"/>\n")
                try:
                    # UI使用度显示：转动关节写回URDF时转换为弧度
                    if jt == 'revolute':
                        lo = math.radians(float(lower))
                        up = math.radians(float(upper))
                    else:
                        lo = float(lower)
                        up = float(upper)
                except:
                    lo, up = (-3.14159, 3.14159) if jt=='revolute' else (-0.1, 0.1)
                # 使用更高精度的格式化，保持数值精度
                out.append(f"    <limit lower=\"{lo}\" upper=\"{up}\" effort=\"{effort or '300'}\" velocity=\"{vel or '2.0'}\"/>\n")
                # 添加dynamics标签
                out.append("    <dynamics damping=\"0.5\"/>\n")
            
            out.append("  </joint>\n\n")
            prev = link
        
        out.append("</robot>\n")
        return ''.join(out)
    
    def _combined_build_visual_xml(self, geom, geom_param, mesh_path, mesh_scale, urdf_dir=None):
        """构建视觉几何XML（对应realtime_dual_gui的_combined_build_visual_xml方法）"""
        if (geom or '').lower() == 'mesh' or mesh_path:
            mscale = mesh_scale.strip() if mesh_scale else '1 1 1'
            if mesh_path and os.path.exists(mesh_path):
                return f"<mesh filename=\"{mesh_path}\" scale=\"{mscale}\"/>"
            return f"<mesh filename=\"{mesh_path}\" scale=\"{mscale}\"/>"
        
        # primitives
        ps = (geom_param or '').split()
        if (geom or '').lower() == 'cylinder' and len(ps)>=2:
            return f"<cylinder radius=\"{ps[0]}\" length=\"{ps[1]}\"/>"
        if (geom or '').lower() == 'sphere' and len(ps)>=1:
            return f"<sphere radius=\"{ps[0]}\"/>"
        # default box
        if len(ps)==3:
            return f"<box size=\"{ps[0]} {ps[1]} {ps[2]}\"/>"
        return "<box size=\"0.06 0.06 0.10\"/>"
    
    def save_urdf_to_file(self):
        """保存URDF到文件（对应realtime_dual_gui的save_urdf_to_file方法）"""
        # 生成当前URDF内容
        rows = []
        for item_id in self.joint_params_tree.get_children():
            if item_id in self.joint_full_data:
                rows.append(self.joint_full_data[item_id])
        
        if not rows:
            ErrorHandler.show_warning("警告", "没有关节参数可保存")
            return
        
        filename = filedialog.asksaveasfilename(
            title="保存URDF文件",
            defaultextension=".urdf",
            filetypes=[("URDF文件", "*.urdf"), ("所有文件", "*.*")]
        )
        
        if filename:
            try:
                urdf_content = self._combined_build_urdf(rows)
                with open(filename, 'w', encoding='utf-8') as f:
                    f.write(urdf_content)
                ErrorHandler.show_info("成功", "URDF文件保存成功")
            except Exception as e:
                ErrorHandler.show_error("错误", f"保存URDF文件失败: {str(e)}")
    
    # 已移除: load_urdf_from_file 功能（请使用“生成URDF并加载”或“保存URDF”）。

    def _parse_urdf_joints(self, urdf_file):
        """解析URDF文件中的关节参数和机器人名称"""
        try:
            tree = ET.parse(urdf_file)
            root = tree.getroot()
            
            # 获取机器人名称
            robot_name = root.get('name', os.path.splitext(os.path.basename(urdf_file))[0])
            
            joint_params = []
            joint_idx = 1
            has_base_joint = False  # 标记是否已有底座关节
            
            for joint in root.findall('joint'):
                joint_type = joint.get('type', 'revolute')
                
                # 检查是否为底座关节（通过关节名称或父链接判断）
                joint_name = joint.get('name', '')
                parent_link = joint.find('parent')
                parent_link_name = parent_link.get('link') if parent_link is not None else ''
                
                # 如果是连接到base_link的固定关节，将其识别为底座类型
                if joint_type == 'fixed' and (parent_link_name == 'base_link' or 'base' in joint_name.lower()):
                    joint_type = 'base'  # 将底座固定关节标记为base类型
                    has_base_joint = True  # 标记已找到底座关节
                elif joint_type == 'fixed':
                    continue  # 跳过其他固定关节
                
                # 如果是base类型关节，也标记为已有底座
                if joint_type == 'base':
                    has_base_joint = True
                
                # 获取原点信息
                origin = joint.find('origin')
                origin_xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
                origin_rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
                
                # 获取轴向信息
                axis = joint.find('axis')
                axis_xyz = axis.get('xyz', '0 0 1') if axis is not None else '0 0 1'
                # 转换轴向为简单格式
                if axis_xyz == '1 0 0':
                    axis_simple = 'X'
                elif axis_xyz == '0 1 0':
                    axis_simple = 'Y'
                else:
                    axis_simple = 'Z'
                
                # 获取限制信息
                limit = joint.find('limit')
                if limit is not None:
                    lower = limit.get('lower', '-3.14')
                    upper = limit.get('upper', '3.14')
                    effort = limit.get('effort', '300')
                    velocity = limit.get('velocity', '2.0')
                    
                    # UI统一以度显示：转动关节将弧度转换为度
                    try:
                        if joint_type == 'revolute':
                            lower = str(math.degrees(float(lower)))
                            upper = str(math.degrees(float(upper)))
                    except Exception:
                        pass
                else:
                    # 若URDF未提供limit，转动关节默认给出度制范围
                    lower = '-179' if joint_type == 'revolute' else '-0.1'
                    upper = '179' if joint_type == 'revolute' else '0.1'
                    effort = '300'
                    velocity = '2.0'
                
                # 获取对应链接的质量信息
                child_link_name = joint.find('child').get('link') if joint.find('child') is not None else ''
                mass = '1.0'
                if child_link_name:
                    for link in root.findall('link'):
                        if link.get('name') == child_link_name:
                            inertial = link.find('inertial')
                            if inertial is not None:
                                mass_elem = inertial.find('mass')
                                if mass_elem is not None:
                                    mass = mass_elem.get('value', '1.0')
                            break
                
                # 获取几何信息（从视觉元素）
                geom = 'box'
                geom_param = '0.06 0.06 0.10'
                mesh_path = ''
                mesh_scale = '1 1 1'
                
                if child_link_name:
                    for link in root.findall('link'):
                        if link.get('name') == child_link_name:
                            visual = link.find('visual')
                            if visual is not None:
                                geometry = visual.find('geometry')
                                if geometry is not None:
                                    # 检查几何类型
                                    box = geometry.find('box')
                                    cylinder = geometry.find('cylinder')
                                    sphere = geometry.find('sphere')
                                    mesh = geometry.find('mesh')
                                    
                                    if box is not None:
                                        geom = 'box'
                                        geom_param = box.get('size', '0.06 0.06 0.10')
                                    elif cylinder is not None:
                                        geom = 'cylinder'
                                        radius = cylinder.get('radius', '0.03')
                                        length = cylinder.get('length', '0.10')
                                        geom_param = f"{radius} {length}"
                                    elif sphere is not None:
                                        geom = 'sphere'
                                        geom_param = sphere.get('radius', '0.03')
                                    elif mesh is not None:
                                        geom = 'mesh'
                                        mesh_path = mesh.get('filename', '')
                                        mesh_scale = mesh.get('scale', '1 1 1')
                            break
                
                # 构建完整数据元组
                # idx,joint_type,origin_xyz,origin_rpy,axis,lower,upper,effort,velocity,init,geom,geom_param,mesh,mesh_scale,mass
                joint_data = (
                    str(joint_idx),     # idx
                    joint_type,         # joint_type
                    origin_xyz,         # origin_xyz
                    origin_rpy,         # origin_rpy
                    axis_simple,        # axis
                    lower,              # lower
                    upper,              # upper
                    effort,             # effort
                    velocity,           # velocity
                    '0',                # init
                    geom,               # geom
                    geom_param,         # geom_param
                    mesh_path,          # mesh
                    mesh_scale,         # mesh_scale
                    mass                # mass
                )
                
                joint_params.append(joint_data)
                joint_idx += 1
            
            # 如果没有找到底座关节，自动添加一个
            if not has_base_joint:
                # 解析base_link的几何信息
                base_geom = 'box'
                base_geom_param = '0.1 0.1 0.05'
                base_mesh_path = ''
                base_mesh_scale = '1 1 1'
                base_mass = '1.0'
                
                # 查找base_link的信息
                for link in root.findall('link'):
                    if link.get('name') == 'base_link':
                        # 解析visual几何信息
                        visual = link.find('visual')
                        if visual is not None:
                            geometry = visual.find('geometry')
                            if geometry is not None:
                                box = geometry.find('box')
                                cylinder = geometry.find('cylinder')
                                sphere = geometry.find('sphere')
                                mesh = geometry.find('mesh')
                                
                                if box is not None:
                                    base_geom = 'box'
                                    base_geom_param = box.get('size', '0.1 0.1 0.05')
                                elif cylinder is not None:
                                    base_geom = 'cylinder'
                                    radius = cylinder.get('radius', '0.05')
                                    length = cylinder.get('length', '0.05')
                                    base_geom_param = f"{radius} {length}"
                                elif sphere is not None:
                                    base_geom = 'sphere'
                                    base_geom_param = sphere.get('radius', '0.05')
                                elif mesh is not None:
                                    base_geom = 'mesh'
                                    base_mesh_path = mesh.get('filename', '')
                                    base_mesh_scale = mesh.get('scale', '1 1 1')
                        
                        # 解析质量信息
                        inertial = link.find('inertial')
                        if inertial is not None:
                            mass_elem = inertial.find('mass')
                            if mass_elem is not None:
                                base_mass = mass_elem.get('value', '1.0')
                        break
                
                # 创建默认底座关节数据（编号为0）
                base_joint_data = (
                    '0',                # idx
                    'base',             # joint_type
                    '0 0 0',            # origin_xyz
                    '0 0 0',            # origin_rpy
                    'Z',                # axis
                    '0',                # lower
                    '0',                # upper
                    '0',                # effort
                    '0',                # velocity
                    '0',                # init
                    base_geom,          # geom
                    base_geom_param,    # geom_param
                    base_mesh_path,     # mesh
                    base_mesh_scale,    # mesh_scale
                    base_mass           # mass
                )
                
                # 将底座关节插入到列表开头
                joint_params.insert(0, base_joint_data)
                
                # 重新调整其他关节的编号（从1开始）
                updated_joint_params = []
                for i, joint_data in enumerate(joint_params):
                    if i == 0:  # 底座关节保持编号0
                        updated_joint_params.append(joint_data)
                    else:  # 其他关节编号从1开始
                        updated_data = list(joint_data)
                        updated_data[0] = str(i)  # 更新idx
                        updated_joint_params.append(tuple(updated_data))
                
                joint_params = updated_joint_params
            
            return joint_params, robot_name
            
        except Exception as e:
            if hasattr(self.main_framework, 'log_message'):
                self.main_framework.log_message(f"解析URDF失败: {str(e)}")
            return [], ''
    
    # ================= 新增：机械臂配置分区 =================
    def create_robot_config_section(self, parent):
        group = ttk.LabelFrame(parent, text="机械臂配置（URDF/基座位姿）", padding=10)
        group.pack(fill=tk.X, padx=10, pady=5)

        # 读取默认配置（从项目根 config.json，失败则给出默认）
        default_model = ""
        default_pos = [0.0, 0.0, 0.0]
        default_rpy = [0.0, 0.0, 0.0]
        try:
            project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
            cfg_path = os.path.join(project_root, "config.json")
            if os.path.exists(cfg_path):
                with open(cfg_path, "r", encoding="utf-8") as f:
                    cfg = json.load(f)
                robot_cfg = (cfg or {}).get("robot", {})
                model_path = robot_cfg.get("model_path") or ""
                # 归一化为绝对路径
                if model_path and not os.path.isabs(model_path):
                    model_path = os.path.join(project_root, model_path)
                default_model = _fix_drive_prefix(model_path)  # 防御性修正
                default_pos = robot_cfg.get("base_position") or default_pos
                default_rpy = robot_cfg.get("base_orientation") or default_rpy
        except Exception:
            pass

        # 行1：模型路径
        ttk.Label(group, text="模型路径:").grid(row=0, column=0, sticky=tk.W, pady=2)
        self.robot_model_path_var = tk.StringVar(value=default_model)
        entry = ttk.Entry(group, textvariable=self.robot_model_path_var, width=50)
        entry.grid(row=0, column=1, columnspan=3, sticky=tk.W+tk.E, padx=(5, 5), pady=2)

        def browse_model():
            filename = filedialog.askopenfilename(
                title="选择URDF模型文件",
                filetypes=[("URDF 文件", "*.urdf"), ("所有文件", "*.*")]
            )
            if filename:
                self.robot_model_path_var.set(filename)

        ttk.Button(group, text="浏览", command=browse_model).grid(row=0, column=4, padx=(0,0), pady=2)

        # 行2：基座位置 XYZ
        ttk.Label(group, text="基座位置:").grid(row=1, column=0, sticky=tk.W, pady=2)
        self.base_pos_x = tk.DoubleVar(value=float(default_pos[0]))
        self.base_pos_y = tk.DoubleVar(value=float(default_pos[1]))
        self.base_pos_z = tk.DoubleVar(value=float(default_pos[2]))
        ttk.Label(group, text="X:").grid(row=1, column=1, sticky=tk.E); ttk.Entry(group, textvariable=self.base_pos_x, width=8).grid(row=1, column=2, sticky=tk.W, padx=(2,10))
        ttk.Label(group, text="Y:").grid(row=1, column=3, sticky=tk.E); ttk.Entry(group, textvariable=self.base_pos_y, width=8).grid(row=1, column=4, sticky=tk.W)

        ttk.Label(group, text="Z:").grid(row=1, column=5, sticky=tk.E); 
        pos_z_entry = ttk.Entry(group, textvariable=self.base_pos_z, width=8)
        pos_z_entry.grid(row=1, column=6, sticky=tk.W)

        # 行3：基座姿态 RPY
        ttk.Label(group, text="基座姿态:").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.base_r = tk.DoubleVar(value=float(default_rpy[0]))
        self.base_p = tk.DoubleVar(value=float(default_rpy[1]))
        self.base_y = tk.DoubleVar(value=float(default_rpy[2]))
        ttk.Label(group, text="滚转:").grid(row=2, column=1, sticky=tk.E); ttk.Entry(group, textvariable=self.base_r, width=8).grid(row=2, column=2, sticky=tk.W, padx=(2,10))
        ttk.Label(group, text="俯仰:").grid(row=2, column=3, sticky=tk.E); ttk.Entry(group, textvariable=self.base_p, width=8).grid(row=2, column=4, sticky=tk.W)
        ttk.Label(group, text="偏航:").grid(row=2, column=5, sticky=tk.E); ttk.Entry(group, textvariable=self.base_y, width=8).grid(row=2, column=6, sticky=tk.W)

        # 行4：操作按钮
        btns = ttk.Frame(group)
        btns.grid(row=3, column=0, columnspan=7, sticky=tk.W, pady=(6,0))
        ttk.Button(btns, text="加载到仿真", command=self._load_robot_into_sim).pack(side=tk.LEFT, padx=5)
        ttk.Button(btns, text="保存到配置", command=self._save_robot_to_config).pack(side=tk.LEFT, padx=5)

        # 列配置
        group.columnconfigure(1, weight=1)

    def _load_robot_into_sim(self):
        """根据当前输入加载模型到PyBullet，并在界面中同步显示底座与每轴参数"""
        try:
            model_path = _fix_drive_prefix((self.robot_model_path_var.get() or "").strip())
            if not model_path:
                ErrorHandler.show_warning("警告", "请先选择URDF模型文件")
                return
            # 归一化路径，避免 C:\\d: 前缀
            model_path = model_path.replace("C:\\d:", "d:")
            if not os.path.isabs(model_path):
                project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
                model_path = os.path.join(project_root, model_path)
            # 基础校验
            if not os.path.exists(model_path):
                ErrorHandler.show_warning("警告", f"模型文件不存在:\n{model_path}")
                return

            base_pos = [float(self.base_pos_x.get()), float(self.base_pos_y.get()), float(self.base_pos_z.get())]
            rpy = [float(self.base_r.get()), float(self.base_p.get()), float(self.base_y.get())]

            # 1) 优先通过主流程加载
            loaded_via_main = False
            apply_cb = getattr(self.main_framework, "apply_config", None)
            if callable(apply_cb):
                try:
                    project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
                    cfg_path = os.path.join(project_root, "config.json")
                    cfg = {}
                    try:
                        with open(cfg_path, "r", encoding="utf-8") as f:
                            cfg = json.load(f) or {}
                    except Exception:
                        cfg = {}

                    robot = cfg.get("robot", {})
                    robot["model_path"] = model_path
                    robot["base_position"] = base_pos
                    robot["base_orientation"] = rpy
                    cfg["robot"] = robot

                    # 在调用主流程前，若当前会话中已有机器人，先移除，避免重复
                    try:
                        if hasattr(self.main_framework, 'scene_objects') and self.main_framework.scene_objects.get('robot'):
                            self._pb().removeBody(self.main_framework.scene_objects['robot'])
                            self.main_framework.scene_objects['robot'] = None
                    except Exception:
                        pass

                    apply_cb(cfg)
                    loaded_via_main = True
                    if hasattr(self.main_framework, 'log_message'):
                        self.main_framework.log_message(f"已应用配置并重载机器人: {model_path}")
                        self.main_framework.log_message(f"基座位置: {base_pos}, 姿态(RPY): {rpy}")
                except Exception as ee:
                    if hasattr(self.main_framework, 'log_message'):
                        self.main_framework.log_message(f"主流程应用失败，回退直连加载: {ee}")

            # 2) 回退：直接在当前 PyBullet 会话中加载 URDF
            if not loaded_via_main:
                base_orn = _rpy_to_quat(rpy)
                # 移除旧机器人
                if hasattr(self.main_framework, 'scene_objects') and self.main_framework.scene_objects.get('robot'):
                    try:
                        self._pb().removeBody(self.main_framework.scene_objects['robot'])
                    except Exception:
                        pass
                    self.main_framework.scene_objects['robot'] = None

                robot_id = self._pb().loadURDF(model_path, base_pos, base_orn, useFixedBase=True)
                if hasattr(self.main_framework, 'scene_objects'):
                    self.main_framework.scene_objects['robot'] = robot_id

                if hasattr(self.main_framework, 'log_message'):
                    self.main_framework.log_message(f"模型已加载: {model_path}")
                    self.main_framework.log_message(f"基座位置: {base_pos}, 姿态(RPY): {rpy}")

            # 3) 解析URDF，同步到底座与每轴参数表格
            try:
                joint_params, robot_name = self._parse_urdf_joints(model_path)

                # 更新装配名称和自由度（仅统计可动关节）
                if robot_name:
                    self.assembly_name_var.set(robot_name)
                movable_count = sum(1 for joint in joint_params if joint[1] in ['revolute', 'prismatic']) if joint_params else 0
                if movable_count:
                    self.assembly_dof_var.set(movable_count)

                # 刷新表格数据
                for item in _tv_items(self.joint_params_tree):
                    try:
                        self.joint_params_tree.delete(item)
                    except Exception:
                        pass
                self.joint_full_data = {}
                for i, joint_data in enumerate(joint_params or []):
                    item_id = f"joint_{i}"
                    self.joint_full_data[item_id] = joint_data
                    display_vals = (
                        joint_data[0],   # idx
                        joint_data[1],   # joint_type（含底座）
                        joint_data[4],   # axis
                        joint_data[5],   # lower
                        joint_data[6],   # upper
                        joint_data[7],   # effort
                        joint_data[8],   # velocity
                        joint_data[14]   # mass
                    )
                    self.joint_params_tree.insert('', 'end', iid=item_id, values=display_vals)

                # 更新统计信息标签
                self.update_dof_info()

                # 友好提示
                base_count = sum(1 for joint in (joint_params or []) if joint[1] == 'base')
                msg = f"机器人已加载到仿真中\n可动关节: {movable_count}，底座: {base_count}"
                ErrorHandler.show_info("成功", msg)
            except Exception:
                # 解析失败不影响加载，仅记录日志
                if hasattr(self.main_framework, 'log_message'):
                    self.main_framework.log_message("URDF解析失败，未刷新每轴参数表格")
                ErrorHandler.show_info("成功", "机器人已加载到仿真中")
        except Exception as e:
            ErrorHandler.show_error("错误", f"加载机器人失败: {e}")

    def _save_robot_to_config(self):
        """将当前输入保存回项目根 config.json"""
        try:
            project_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
            cfg_path = os.path.join(project_root, "config.json")
            cfg = {}
            if os.path.exists(cfg_path):
                with open(cfg_path, "r", encoding="utf-8") as f:
                    cfg = json.load(f) or {}

            # 写入 robot 节点
            robot = cfg.get("robot", {})
            # 尽量保存为相对路径
            model_path = _fix_drive_prefix((self.robot_model_path_var.get() or "").strip())
            if os.path.isabs(model_path) and model_path.lower().startswith(project_root.lower()):
                model_path = os.path.relpath(model_path, project_root).replace("\\", "/")
            robot["model_path"] = model_path
            robot["base_position"] = [float(self.base_pos_x.get()), float(self.base_pos_y.get()), float(self.base_pos_z.get())]
            robot["base_orientation"] = [float(self.base_r.get()), float(self.base_p.get()), float(self.base_y.get())]
            cfg["robot"] = robot

            with open(cfg_path, "w", encoding="utf-8") as f:
                json.dump(cfg, f, ensure_ascii=False, indent=2)

            ErrorHandler.show_info("成功", "已保存到 config.json")
            if hasattr(self.main_framework, 'log_message'):
                self.main_framework.log_message("💾 机器人配置已写入 config.json")
        except Exception as e:
            ErrorHandler.show_error("错误", f"保存配置失败: {e}")

    # 每轴控制模块已删除

    def get_frame(self):
        """获取主框架"""
        return self.frame
    
    def update_realtime_data(self):
        """更新实时数据（由主框架调用）"""
        pass