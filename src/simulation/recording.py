"""
仿真数据录制模块
提供SimulationRecorder类，用于记录机械臂执行过程中的所有关键数据
"""
import json
import time
from datetime import datetime
from typing import Dict, List, Any, Optional
import pybullet as p


class SimulationRecorder:

    # 文件内部常量
    MAX_FRAMES_PER_SECOND = 60  # 最大录制帧率
    DEFAULT_FRAME_INTERVAL = 1.0 / 30  # 默认帧间隔（30fps）

    def __init__(self):
        self.is_recording = False
        self.start_time = None
        self.recording_data = None
        self.last_frame_time = 0
        self.frame_interval = self.DEFAULT_FRAME_INTERVAL

    def start_recording(self, config: Dict[str, Any], task_points: Dict[str, Any]):
        """开始录制仿真数据"""
        if self.is_recording:
            return

        self.is_recording = True
        self.start_time = time.time()
        self.last_frame_time = 0

        # 初始化录制数据结构
        self.recording_data = {
            "metadata": {
                "timestamp": datetime.now().isoformat(),
                "start_time": self.start_time,
                "config": config,
                "task_points": task_points,
                "version": "1.0"
            },
            "frames": [],
            "path_data": {
                "planned_path": [],
                "executed_path": []
            },
            "events": []
        }

    def stop_recording(self) -> Optional[Dict[str, Any]]:
        """停止录制并返回录制数据"""
        if not self.is_recording:
            return None

        self.is_recording = False

        # 添加结束时间信息
        if self.recording_data:
            self.recording_data["metadata"]["end_time"] = time.time()
            self.recording_data["metadata"]["duration"] = (
                self.recording_data["metadata"]["end_time"] -
                self.recording_data["metadata"]["start_time"]
            )

        return self.recording_data

    def record_frame(self, joint_positions: List[float], object_position: List[float],
                    physics_client: int, robot_id: int, end_effector_index: int):
        """记录一帧数据"""
        if not self.is_recording:
            return

        current_time = time.time() - self.start_time

        # 控制帧率，避免数据过多
        if current_time - self.last_frame_time < self.frame_interval:
            return

        self.last_frame_time = current_time

        # 获取末端执行器位置
        end_effector_state = p.getLinkState(
            robot_id, end_effector_index, physicsClientId=physics_client
        )
        end_effector_position = list(end_effector_state[0])

        frame_data = {
            "time": current_time,
            "joint_positions": joint_positions[:],  # 复制列表
            "end_effector_position": end_effector_position,
            "object_position": object_position[:] if object_position else None
        }

        self.recording_data["frames"].append(frame_data)

    def record_event(self, event_type: str, description: str, data: Dict[str, Any] = None):
        """记录关键事件"""
        if not self.is_recording:
            return

        event_data = {
            "time": time.time() - self.start_time,
            "type": event_type,
            "description": description,
            "data": data or {}
        }

        self.recording_data["events"].append(event_data)

    def record_planned_path(self, path: List[List[float]]):
        """记录规划的路径"""
        if not self.is_recording:
            return

        self.recording_data["path_data"]["planned_path"] = [
            config[:] for config in path  # 深拷贝路径数据
        ]

    def save_to_file(self, filename: str = None) -> str:
        """保存录制数据到文件"""
        if not self.recording_data:
            raise ValueError("No recording data to save")

        if filename is None:
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename = f"simulation_recording_{timestamp}.json"

        # 确保文件扩展名正确
        if not filename.endswith('.json'):
            filename += '.json'

        try:
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(self.recording_data, f, indent=2, ensure_ascii=False)
            return filename
        except Exception as e:
            raise RuntimeError(f"Failed to save recording: {str(e)}")

    def get_recording_status(self) -> Dict[str, Any]:
        """获取录制状态信息"""
        if not self.is_recording:
            return {"is_recording": False, "duration": 0, "frames": 0}

        current_duration = time.time() - self.start_time
        frame_count = len(self.recording_data["frames"]) if self.recording_data else 0

        return {
            "is_recording": True,
            "duration": current_duration,
            "frames": frame_count
        }