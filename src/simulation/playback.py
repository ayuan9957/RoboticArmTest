"""
仿真数据回放模块
提供SimulationPlayer类，用于回放录制的仿真数据
"""
import json
import time
from typing import Dict, List, Any, Optional, Tuple
import pybullet as p


class SimulationPlayer:

    # 文件内部常量
    DEFAULT_PLAYBACK_SPEED = 1.0  # 默认回放速度
    MIN_PLAYBACK_SPEED = 0.1      # 最小回放速度
    MAX_PLAYBACK_SPEED = 5.0      # 最大回放速度
    FRAME_INTERPOLATION_THRESHOLD = 0.05  # 帧插值阈值（秒）

    def __init__(self):
        self.recording_data = None
        self.is_playing = False
        self.is_paused = False
        self.current_frame_index = 0
        self.playback_start_time = None
        self.pause_duration = 0
        self.playback_speed = self.DEFAULT_PLAYBACK_SPEED

    def load_recording(self, filename: str) -> bool:
        """加载录制文件"""
        try:
            with open(filename, 'r', encoding='utf-8') as f:
                self.recording_data = json.load(f)

            # 验证数据格式
            if not self._validate_recording_data():
                self.recording_data = None
                return False

            self.reset_playback()
            return True

        except Exception as e:
            print(f"Failed to load recording: {str(e)}")
            return False

    def _validate_recording_data(self) -> bool:
        """验证录制数据格式"""
        if not self.recording_data:
            return False

        required_keys = ["metadata", "frames"]
        for key in required_keys:
            if key not in self.recording_data:
                return False

        if not isinstance(self.recording_data["frames"], list):
            return False

        return True

    def start_playback(self) -> bool:
        """开始回放"""
        if not self.recording_data or not self.recording_data["frames"]:
            return False

        self.is_playing = True
        self.is_paused = False
        self.playback_start_time = time.time()
        self.pause_duration = 0

        return True

    def pause_playback(self):
        """暂停回放"""
        if self.is_playing and not self.is_paused:
            self.is_paused = True
            self._pause_start_time = time.time()

    def resume_playback(self):
        """恢复回放"""
        if self.is_playing and self.is_paused:
            self.is_paused = False
            self.pause_duration += time.time() - self._pause_start_time

    def stop_playback(self):
        """停止回放"""
        self.is_playing = False
        self.is_paused = False
        self.reset_playback()

    def reset_playback(self):
        """重置回放状态"""
        self.current_frame_index = 0
        self.playback_start_time = None
        self.pause_duration = 0

    def set_playback_speed(self, speed: float):
        """设置回放速度"""
        self.playback_speed = max(
            self.MIN_PLAYBACK_SPEED,
            min(self.MAX_PLAYBACK_SPEED, speed)
        )

    def seek_to_frame(self, frame_index: int) -> bool:
        """跳转到指定帧"""
        if not self.recording_data or not self.recording_data["frames"]:
            return False

        max_index = len(self.recording_data["frames"]) - 1
        self.current_frame_index = max(0, min(frame_index, max_index))

        # 调整播放时间
        if self.is_playing:
            target_time = self.recording_data["frames"][self.current_frame_index]["time"]
            self.playback_start_time = time.time() - (target_time / self.playback_speed)
            self.pause_duration = 0

        return True

    def seek_to_time(self, target_time: float) -> bool:
        """跳转到指定时间"""
        if not self.recording_data or not self.recording_data["frames"]:
            return False

        # 找到最接近目标时间的帧
        best_frame_index = 0
        min_diff = float('inf')

        for i, frame in enumerate(self.recording_data["frames"]):
            diff = abs(frame["time"] - target_time)
            if diff < min_diff:
                min_diff = diff
                best_frame_index = i

        return self.seek_to_frame(best_frame_index)

    def get_current_frame_data(self) -> Optional[Dict[str, Any]]:
        """获取当前帧数据"""
        if not self.recording_data or not self.recording_data["frames"]:
            return None

        if not self.is_playing:
            # 如果没有播放，返回第一帧
            return self.recording_data["frames"][0]

        # 计算当前应该播放的时间
        current_real_time = time.time()
        if self.is_paused:
            current_real_time = self._pause_start_time

        elapsed_time = (current_real_time - self.playback_start_time - self.pause_duration) * self.playback_speed

        # 找到对应时间的帧
        frames = self.recording_data["frames"]

        # 如果播放完毕
        if elapsed_time >= frames[-1]["time"]:
            self.stop_playback()
            return frames[-1]

        # 找到当前时间对应的帧
        for i, frame in enumerate(frames):
            if frame["time"] >= elapsed_time:
                self.current_frame_index = i
                return frame

        # 默认返回最后一帧
        return frames[-1]

    def apply_frame_to_simulation(self, arm_controller, physics_client: int, robot_id: int,
                                 transport_object_id: int = None) -> bool:
        """将当前帧数据应用到仿真环境"""
        frame_data = self.get_current_frame_data()
        if not frame_data:
            return False

        try:
            # 设置机械臂关节位置
            joint_positions = frame_data["joint_positions"]
            arm_controller.set_joint_positions(joint_positions)

            # 如果有运输物体，设置其位置
            if transport_object_id is not None and frame_data.get("object_position"):
                p.resetBasePositionAndOrientation(
                    transport_object_id,
                    frame_data["object_position"],
                    [0, 0, 0, 1],
                    physicsClientId=physics_client
                )

            return True

        except Exception as e:
            print(f"Error applying frame to simulation: {str(e)}")
            return False

    def get_playback_status(self) -> Dict[str, Any]:
        """获取回放状态信息"""
        if not self.recording_data:
            return {
                "loaded": False,
                "is_playing": False,
                "is_paused": False,
                "progress": 0.0,
                "current_time": 0.0,
                "total_time": 0.0,
                "current_frame": 0,
                "total_frames": 0
            }

        frames = self.recording_data["frames"]
        total_time = frames[-1]["time"] if frames else 0
        current_time = 0.0
        progress = 0.0

        if self.is_playing and frames:
            current_real_time = time.time()
            if self.is_paused:
                current_real_time = self._pause_start_time

            current_time = (current_real_time - self.playback_start_time - self.pause_duration) * self.playback_speed
            current_time = max(0, min(current_time, total_time))
            progress = current_time / total_time if total_time > 0 else 0

        return {
            "loaded": True,
            "is_playing": self.is_playing,
            "is_paused": self.is_paused,
            "progress": progress,
            "current_time": current_time,
            "total_time": total_time,
            "current_frame": self.current_frame_index,
            "total_frames": len(frames),
            "playback_speed": self.playback_speed
        }

    def get_recording_metadata(self) -> Optional[Dict[str, Any]]:
        """获取录制文件的元数据"""
        if not self.recording_data:
            return None

        return self.recording_data.get("metadata", {})

    def get_events_at_time(self, time_range: Tuple[float, float]) -> List[Dict[str, Any]]:
        """获取指定时间范围内的事件"""
        if not self.recording_data or "events" not in self.recording_data:
            return []

        start_time, end_time = time_range
        events = []

        for event in self.recording_data["events"]:
            event_time = event.get("time", 0)
            if start_time <= event_time <= end_time:
                events.append(event)

        return events

    def get_planned_path(self) -> Optional[List[List[float]]]:
        """获取录制的规划路径"""
        if not self.recording_data:
            return None

        path_data = self.recording_data.get("path_data", {})
        return path_data.get("planned_path", None)