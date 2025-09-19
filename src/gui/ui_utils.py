"""
通用UI工具类
提供统一的UI组件创建方法和样式常量
"""
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from typing import Dict, Any, Callable, Optional, Tuple, Union


class UIConstants:
    """UI常量定义"""
    # 窗口尺寸
    DEFAULT_WINDOW_SIZE = "600x950"
    CONFIG_WINDOW_SIZE = "500x750"
    
    # 颜色配置
    COLORS = {
        "primary": "#00BCD4",
        "success": "#4CAF50", 
        "warning": "#FF9800",
        "danger": "#F44336",
        "info": "#2196F3",
        "secondary": "#607D8B"
    }
    
    # 按钮颜色
    BUTTON_COLORS = {
        "apply": "#4CAF50",
        "save": "#2196F3", 
        "reset": "#FF9800",
        "danger": "#F44336",
        "primary": "#00BCD4",
        "secondary": "#607D8B"
    }
    
    # 字体配置
    FONTS = {
        "title": ("Arial", 12, "bold"),
        "section": ("Arial", 10, "bold"),
        "normal": ("Arial", 9),
        "small": ("Arial", 8)
    }
    
    # 间距配置
    PADDING = {
        "small": 5,
        "medium": 10,
        "large": 20,
        "xlarge": 30
    }
    
    # 输入框宽度配置
    ENTRY_WIDTH = {
        "small": 8,
        "standard": 15,
        "long": 40
    }
    
    # 相机默认设置
    CAMERA_DEFAULTS = {
        "distance": 4.0,
        "yaw": 45,
        "pitch": -30,
        "target": [0, 0, 0]
    }


class UIBuilder:
    """UI构建器，提供统一的组件创建方法"""
    
    @staticmethod
    def create_label(parent: tk.Widget, text: str, row: int = 0, column: int = 0, 
                    sticky: str = "w", font_type: str = "normal", **kwargs) -> tk.Label:
        """创建标签"""
        font = UIConstants.FONTS.get(font_type, UIConstants.FONTS["normal"])
        label = tk.Label(parent, text=text, font=font, **kwargs)
        label.grid(row=row, column=column, sticky=sticky, 
                  padx=UIConstants.PADDING["small"], pady=2)
        return label
    
    @staticmethod
    def create_entry(parent: tk.Widget, textvariable: tk.Variable = None, 
                    row: int = 0, column: int = 1, width: int = 15, 
                    sticky: str = "w", **kwargs) -> tk.Entry:
        """创建输入框"""
        entry = tk.Entry(parent, textvariable=textvariable, width=width, **kwargs)
        entry.grid(row=row, column=column, sticky=sticky,
                  padx=UIConstants.PADDING["small"], pady=2)
        return entry
    
    @staticmethod
    def create_button(parent: tk.Widget, text: str, command: Callable = None,
                     color_type: str = "primary", pack_side: str = None,
                     grid_row: int = None, grid_column: int = None,
                     **kwargs) -> tk.Button:
        """创建按钮"""
        bg_color = UIConstants.BUTTON_COLORS.get(color_type, UIConstants.BUTTON_COLORS["primary"])
        
        button = tk.Button(parent, text=text, command=command, 
                          bg=bg_color, fg="white",
                          padx=UIConstants.PADDING["medium"], **kwargs)
        
        if pack_side:
            button.pack(side=getattr(tk, pack_side.upper()), 
                       padx=UIConstants.PADDING["small"])
        elif grid_row is not None and grid_column is not None:
            button.grid(row=grid_row, column=grid_column,
                       padx=UIConstants.PADDING["small"], pady=2)
        
        return button
    
    @staticmethod
    def create_ttk_button(parent: tk.Widget, text: str, command: Callable = None,
                         pack_side: str = None, grid_row: int = None, 
                         grid_column: int = None, **kwargs) -> ttk.Button:
        """创建TTK按钮"""
        button = ttk.Button(parent, text=text, command=command, **kwargs)
        
        if pack_side:
            button.pack(side=getattr(tk, pack_side.upper()),
                       padx=UIConstants.PADDING["small"])
        elif grid_row is not None and grid_column is not None:
            button.grid(row=grid_row, column=grid_column,
                       padx=UIConstants.PADDING["small"], pady=2)
        
        return button
    
    @staticmethod
    def create_label_entry_pair(parent: tk.Widget, label_text: str, 
                               textvariable: tk.Variable = None,
                               row: int = 0, entry_width: int = 15,
                               **kwargs) -> Tuple[tk.Label, tk.Entry]:
        """创建标签-输入框对"""
        label = UIBuilder.create_label(parent, label_text, row=row, column=0, **kwargs)
        entry = UIBuilder.create_entry(parent, textvariable=textvariable, 
                                     row=row, column=1, width=entry_width)
        return label, entry
    
    @staticmethod
    def create_xyz_inputs(parent: tk.Widget, x_var: tk.Variable, y_var: tk.Variable, 
                         z_var: tk.Variable, row: int = 0, width: int = 8) -> tk.Frame:
        """创建XYZ坐标输入框组"""
        frame = tk.Frame(parent)
        frame.grid(row=row, column=1, sticky="w", padx=UIConstants.PADDING["small"])
        
        # X
        tk.Label(frame, text="X:").grid(row=0, column=0, sticky="w", padx=(0, 2))
        tk.Entry(frame, textvariable=x_var, width=width).grid(row=0, column=1, sticky="w", padx=(0, 8))
        
        # Y  
        tk.Label(frame, text="Y:").grid(row=0, column=2, sticky="w", padx=(0, 2))
        tk.Entry(frame, textvariable=y_var, width=width).grid(row=0, column=3, sticky="w", padx=(0, 8))
        
        # Z
        tk.Label(frame, text="Z:").grid(row=0, column=4, sticky="w", padx=(0, 2))
        tk.Entry(frame, textvariable=z_var, width=width).grid(row=0, column=5, sticky="w")
        
        return frame
    
    @staticmethod
    def create_section_title(parent: tk.Widget, text: str, row: int = 0, 
                           column: int = 0, columnspan: int = 1) -> tk.Label:
        """创建章节标题"""
        label = tk.Label(parent, text=text, font=UIConstants.FONTS["section"])
        label.grid(row=row, column=column, columnspan=columnspan, sticky="w",
                  padx=UIConstants.PADDING["small"], pady=(10, 5))
        return label


class ErrorHandler:
    """统一的错误处理和对话框工具类"""
    
    @staticmethod
    def show_error(title: str, message: str):
        """显示错误对话框"""
        messagebox.showerror(title, message)
    
    @staticmethod
    def show_warning(title: str, message: str):
        """显示警告对话框"""
        messagebox.showwarning(title, message)
    
    @staticmethod
    def show_info(title: str, message: str):
        """显示信息对话框"""
        messagebox.showinfo(title, message)
    
    @staticmethod
    def ask_ok_cancel(title: str, message: str) -> bool:
        """显示确认取消对话框"""
        return messagebox.askokcancel(title, message)
    
    @staticmethod
    def handle_exception(operation_name: str, exception: Exception, 
                        show_dialog: bool = True) -> str:
        """统一异常处理"""
        error_msg = f"{operation_name}失败: {str(exception)}"
        if show_dialog:
            ErrorHandler.show_error("错误", error_msg)
        return error_msg
    
    @staticmethod
    def safe_execute(func: Callable, operation_name: str, 
                    show_success: bool = False, success_msg: str = "") -> bool:
        """安全执行函数，统一异常处理"""
        try:
            result = func()
            if show_success and success_msg:
                ErrorHandler.show_info("成功", success_msg)
            return True
        except Exception as e:
            ErrorHandler.handle_exception(operation_name, e)
            return False


class FileDialogHelper:
    """文件对话框辅助工具"""
    
    @staticmethod
    def open_file(title: str = "选择文件", filetypes: list = None) -> Optional[str]:
        """打开文件对话框"""
        if filetypes is None:
            filetypes = [("所有文件", "*.*")]
        return filedialog.askopenfilename(title=title, filetypes=filetypes)
    
    @staticmethod
    def save_file(title: str = "保存文件", defaultextension: str = "", 
                 filetypes: list = None) -> Optional[str]:
        """保存文件对话框"""
        if filetypes is None:
            filetypes = [("所有文件", "*.*")]
        return filedialog.asksaveasfilename(title=title, 
                                          defaultextension=defaultextension,
                                          filetypes=filetypes)
    
    @staticmethod
    def browse_urdf_file() -> Optional[str]:
        """浏览URDF文件"""
        return FileDialogHelper.open_file(
            title="选择URDF文件",
            filetypes=[("URDF文件", "*.urdf"), ("所有文件", "*.*")]
        )
    
    @staticmethod
    def browse_mesh_file() -> Optional[str]:
        """浏览网格文件"""
        return FileDialogHelper.open_file(
            title="选择网格文件", 
            filetypes=[("STL文件", "*.stl"), ("OBJ文件", "*.obj"), ("所有文件", "*.*")]
        )