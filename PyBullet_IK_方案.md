# PyBullet IK 实施方案

## 1. 背景分析

### 1.1 当前问题
- KDL和PyBullet对URDF的解释存在差异
- 使用KDL计算的IK解在PyBullet中执行时，到达位置偏差约32.8cm
- 这种偏差影响了机械臂作业的精度

### 1.2 核心需求
- **项目目标**：验证机械臂在有障碍物环境中的作业可行性
- **精度要求**：末端执行器定位误差 < 2cm
- **功能要求**：完成取物、避障、运送、放置的完整作业流程

## 2. 解决方案

### 2.1 方案概述
使用PyBullet原生IK求解器替代KDL的IK，同时保留KDL代码供学术研究和对比分析。

### 2.2 方案优势
- **精度提升**：使用PyBullet IK后，定位误差从32.8cm降至0.566cm
- **系统一致性**：IK求解和物理仿真使用同一引擎，避免解释差异
- **简化架构**：减少坐标系转换和补偿计算

### 2.3 保留KDL的价值
- 作为运动学计算的对比基准
- 用于学术研究和算法验证
- 保持代码的完整性和可扩展性

## 3. 实施步骤

### 3.1 修改 `src/robot/arm_controller.py`

#### 修改 `inverse_kinematics` 方法（第138-161行）

**原代码**：
```python
def inverse_kinematics(self, target_position: List[float],
                      target_orientation: List[float] = None,
                      seed_angles: List[float] = None) -> Optional[List[float]]:
    """Calculate inverse kinematics from target pose to joint positions"""
    self._ensure_initialized()

    # Use current joint angles as seed if not provided
    if seed_angles is None:
        seed_angles = self.get_current_joint_positions()

    try:
        joint_angles = self.kinematics_engine.inverse_kinematics(
            target_position, target_orientation, seed_angles
        )

        # Validate solution if found
        if joint_angles is not None:
            if not self.validate_joint_configuration(joint_angles):
                return None

        return joint_angles

    except Exception as e:
        raise RuntimeError(f"Inverse kinematics calculation failed: {e}")
```

**修改为**：
```python
def inverse_kinematics(self, target_position: List[float],
                      target_orientation: List[float] = None,
                      seed_angles: List[float] = None) -> Optional[List[float]]:
    """Calculate inverse kinematics from target pose to joint positions"""
    self._ensure_initialized()

    # Use current joint angles as seed if not provided
    if seed_angles is None:
        seed_angles = self.get_current_joint_positions()

    try:
        # 使用PyBullet的IK求解器以确保与仿真环境的一致性
        import pybullet as p

        pb_solution = p.calculateInverseKinematics(
            self.robot_loader.robot_id,
            self.robot_loader.end_effector_index,
            target_position,
            targetOrientation=target_orientation,
            maxNumIterations=100,
            residualThreshold=0.001,
            physicsClientId=self.physics_client
        )

        # 转换为列表并截取正确的关节数量
        joint_angles = list(pb_solution)[:self.kinematics_engine.get_num_joints()]

        # Validate solution if found
        if joint_angles is not None:
            if not self.validate_joint_configuration(joint_angles):
                return None

        return joint_angles

    except Exception as e:
        raise RuntimeError(f"Inverse kinematics calculation failed: {e}")
```

### 3.2 修改 `src/gui/main_window.py`

#### 修改 `_visualize_path_segment` 方法（第680-681行）

**原代码**：
```python
# 计算插值点的末端位置
pos, _ = self.arm_controller.forward_kinematics(interpolated.tolist())
```

**修改为**：
```python
# 计算插值点的末端位置
# 使用PyBullet获取实际位置以确保路径绘制的准确性
for j, angle in enumerate(interpolated.tolist()):
    p.resetJointState(
        self.arm_controller.robot_loader.robot_id,
        j,
        angle,
        physicsClientId=self.physics_client
    )

# 获取PyBullet的实际末端位置
link_state = p.getLinkState(
    self.arm_controller.robot_loader.robot_id,
    self.arm_controller.robot_loader.end_effector_index,
    physicsClientId=self.physics_client
)
pos = list(link_state[0])
```

## 4. 测试验证

### 4.1 测试内容
1. **精度测试**：验证末端执行器到达目标位置的精度
2. **路径一致性**：确认绘制路径与实际运动路径一致
3. **完整流程**：测试取物→避障→运送→放置的完整作业流程

### 4.2 预期结果
- 定位误差 < 1cm
- 路径绘制与实际运动完全一致
- 成功完成避障和物体运送任务

## 5. 注意事项

### 5.1 KDL代码保留
- 不删除KDL相关代码和文件
- `kinematics.py` 保持不变
- KDL的forward_kinematics仍可用于对比分析

### 5.2 向后兼容
- 接口保持不变，不影响其他模块调用
- 配置文件无需修改

### 5.3 性能考虑
- PyBullet IK可能比KDL稍慢，但精度提升显著
- 对实时性要求不高的任务影响可忽略

## 6. 实施时间表

1. **代码修改**：30分钟
2. **功能测试**：30分钟
3. **文档更新**：15分钟

总计：约1.25小时

## 7. 风险评估

### 7.1 低风险
- 代码改动量小，仅涉及两个方法
- 不影响系统架构
- 保留原有KDL代码

### 7.2 缓解措施
- Git版本控制，可随时回滚
- 充分测试后再正式使用
- 保留测试脚本用于验证

## 8. 结论

使用PyBullet IK是一个实用的解决方案，能够：
1. 满足项目的核心需求（验证作业可行性）
2. 大幅提升系统精度（从32.8cm到0.566cm）
3. 保持代码的简洁性和可维护性

建议立即实施此方案。