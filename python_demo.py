import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation

class AckermannKinematics:
    def __init__(self, wheelbase=1.0):
        self.wheelbase = wheelbase
    
    def update(self, state, cmd, dt):
        x, y, theta, v = state
        steering_angle, acceleration = cmd
        
        # 更新速度
        v += acceleration * dt
        v = max(0.0, min(v, 5.0))  # 限制速度在0-5 m/s
        
        # 计算角速度
        if abs(steering_angle) > 0.001:
            omega = v * np.tan(steering_angle) / self.wheelbase
        else:
            omega = 0.0
        
        # 更新航向角
        theta += omega * dt
        theta = np.arctan2(np.sin(theta), np.cos(theta))  # 归一化到[-π, π]
        
        # 更新位置
        x += v * np.cos(theta) * dt
        y += v * np.sin(theta) * dt
        
        return [x, y, theta, v]

class LQRController:
    def __init__(self):
        # 基础LQR增益矩阵
        # [横向误差权重, 航向误差权重, 速度误差权重]
        self.K_straight = np.array([3.0, 1.0, 0.5])  # 直行时：降低增益，减少抖动
        self.K_curve = np.array([5.0, 3.0, 0.5])     # 过弯时：更大的横向和航向误差权重
        self.wheelbase = 1.0  # 轴距（m）
        # 前馈权重：根据路径曲率动态调整前馈的影响
        self.ff_weight_straight = 0.2  # 进一步降低直行前馈权重
        self.ff_weight_curve = 0.7     # 过弯时前馈权重较大，提高提前转向效果
        self.prev_steering_angle = 0.0  # 保存上一时刻转向角，用于平滑
        self.steering_angle_rate_limit = np.pi / 16  # 转向角变化率限制（11.25°/步）
    
    def compute_control(self, state, error, desired_v, feedforward=None):
        # 状态误差向量 [e_y, e_theta, e_v]
        e = np.array([error['lateral'], error['heading'], desired_v - state[3]])
        
        # 1. 针对不同路径曲率优化增益矩阵
        K = self.K_straight  # 默认使用直行增益
        ff_weight = self.ff_weight_straight  # 默认直行前馈权重
        steering_angle_ff = 0.0
        
        if feedforward is not None:
            curvature = feedforward['path_curvature']
            curvature_magnitude = abs(curvature)
            
            # 根据曲率动态调整增益矩阵
            # 曲率越大，使用更偏向过弯的增益矩阵
            if curvature_magnitude > 0.1:  # 曲率阈值，调整转向特性
                K = self.K_curve
                ff_weight = self.ff_weight_curve
            elif curvature_magnitude < 0.02:  # 接近直行，进一步降低前馈权重
                ff_weight = 0.05  # 几乎不使用前馈，减少直线路径干扰
            
            # 2. 添加路径曲率前馈：steering_angle_ff = arctan(L * curvature)
            # 前馈转向角：基于路径曲率，提前调整转向
            steering_angle_ff = np.arctan2(self.wheelbase * curvature, 1.0)
            # 对前馈转向角进行平滑处理，特别是在直线路径上
            steering_angle_ff = np.clip(steering_angle_ff, -np.pi/16, np.pi/16)  # 进一步限制前馈转向角范围
        
        # 3. 计算反馈转向角
        steering_angle_fb = np.dot(K, e)
        
        # 4. 总转向角 = 前馈项（带权重） + 反馈项
        # 针对不同路径曲率动态调整前馈权重，直线路径上前馈影响更小
        steering_angle = ff_weight * steering_angle_ff + steering_angle_fb
        
        # 5. 转向角平滑处理：限制转向角变化率
        # 减小直行时的抖动画龙问题
        steering_angle_change = steering_angle - self.prev_steering_angle
        steering_angle_change = np.clip(steering_angle_change, -self.steering_angle_rate_limit, self.steering_angle_rate_limit)
        steering_angle = self.prev_steering_angle + steering_angle_change
        
        # 6. 调整转向角限制为±45°（阿克曼底盘实际物理限制）
        max_steering_angle = np.pi / 4  # 45°转换为弧度
        steering_angle = max(-max_steering_angle, min(steering_angle, max_steering_angle))
        
        # 保存当前转向角，用于下一时刻平滑
        self.prev_steering_angle = steering_angle
        
        # 7. 计算加速度命令：基于速度误差
        velocity_error = desired_v - state[3]
        # 加速度增益，根据速度误差动态调整
        K_acc = 1.0
        acceleration = K_acc * velocity_error
        
        # 8. 限制加速度
        max_acceleration = 1.5  # 进一步提高加速度，提高通行效率
        acceleration = max(-max_acceleration, min(acceleration, max_acceleration))
        
        return [steering_angle, acceleration]

class PathTracker:
    def __init__(self, path, controller, kinematics):
        self.path = path
        self.controller = controller
        self.kinematics = kinematics
        self.max_v = 1.5  # 最大速度（用户要求）
        self.base_v = 1.5  # 直线行驶时的基础速度（等于最大速度）
        self.min_v = 0.5  # 最小速度，考虑通行效率
        self.lookahead_distance = 1.5  # 缩短前瞻距离，提高过弯时的响应速度
        self.error_threshold = 0.05  # 横向误差阈值，用于平衡效率和精度
    
    def calculate_error(self, state):
        x, y, theta, v = state
        
        # 找到最近的路径点
        min_dist = float('inf')
        nearest_idx = 0
        for i, (px, py, ptheta, _) in enumerate(self.path):
            dist = np.sqrt((x-px)**2 + (y-py)**2)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        # 计算前瞻点索引，考虑车辆行驶方向
        lookahead_idx = nearest_idx
        current_dist = 0.0
        while lookahead_idx < len(self.path) - 1 and current_dist < self.lookahead_distance:
            px1, py1, _, _ = self.path[lookahead_idx]
            px2, py2, _, _ = self.path[lookahead_idx + 1]
            segment_dist = np.sqrt((px2-px1)**2 + (py2-py1)**2)
            if current_dist + segment_dist > self.lookahead_distance:
                break
            current_dist += segment_dist
            lookahead_idx += 1
        
        # 使用前瞻点计算误差
        px, py, ptheta, _ = self.path[lookahead_idx]
        
        # 计算向量 (dx, dy)
        dx = px - x
        dy = py - y
        
        # 路径方向向量
        path_dx = np.cos(ptheta)
        path_dy = np.sin(ptheta)
        
        # 垂直于路径的单位向量（指向路径左侧）
        normal_dx = -path_dy
        normal_dy = path_dx
        
        # 横向误差 = (dx, dy) · (normal_dx, normal_dy)
        # 车辆在路径左侧为正，右侧为负
        lateral_error = dx * normal_dx + dy * normal_dy
        
        # 航向误差
        # 计算车辆航向与路径方向的夹角
        vehicle_dx = np.cos(theta)
        vehicle_dy = np.sin(theta)
        
        # 计算叉积，车辆方向向量 × 路径方向向量
        cross_product = vehicle_dx * path_dy - vehicle_dy * path_dx
        dot_product = vehicle_dx * path_dx + vehicle_dy * path_dy
        
        # 航向误差：正号表示需要向右转，负号表示需要向左转
        heading_error = np.arctan2(cross_product, dot_product)
        
        return {'lateral': lateral_error, 'heading': heading_error}
    
    def calculate_desired_velocity(self, state):
        """根据路径曲率和横向控制误差计算期望速度，确保直行和过弯时横向误差都较小
        
        Args:
            state: 当前车辆状态
            
        Returns:
            float: 期望速度
        """
        x, y, theta, v = state
        
        # 找到最近的路径点
        min_dist = float('inf')
        nearest_idx = 0
        for i, (px, py, _, _) in enumerate(self.path):
            dist = np.sqrt((x-px)**2 + (y-py)**2)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        # 获取当前路径点的曲率
        _, _, ptheta, curvature = self.path[nearest_idx]
        curvature_magnitude = abs(curvature)
        
        # 计算横向误差（用于平衡效率和精度）
        dx = self.path[nearest_idx][0] - x
        dy = self.path[nearest_idx][1] - y
        
        # 路径方向向量
        path_dx = np.cos(ptheta)
        path_dy = np.sin(ptheta)
        
        # 垂直于路径的单位向量
        normal_dx = -path_dy
        normal_dy = path_dx
        
        # 横向误差
        lateral_error = abs(dx * normal_dx + dy * normal_dy)
        
        # 1. 直行时速度规划（曲率小）
        if curvature_magnitude < 0.05:  # 直行或平缓弯道
            # 保持较高速度，同时确保横向误差小
            if lateral_error < self.error_threshold:
                # 误差小，保持最大速度，提高通行效率
                desired_v = self.max_v
            else:
                # 误差大，适当减速提高精度，但保持较高速度
                desired_v = self.max_v * 0.95  # 进一步减小减速比例，提高直线路径速度
        # 2. 接近直行时速度规划（曲率极小）
        elif curvature_magnitude < 0.01:  # 几乎完全直行
            # 允许更高的速度，因为转向平滑性更好
            desired_v = self.max_v
        # 3. 过弯时速度规划（曲率大）
        else:
            # 基于曲率的速度调整，确保过弯安全和精度
            # 曲率越大，速度越低
            k_curvature = 5.0  # 调整减速程度，确保过弯精度
            curvature_factor = 1.0 - min(k_curvature * curvature_magnitude, 0.7)
            
            # 基于横向误差的进一步调整，更注重过弯精度
            k_error = 3.0  # 误差系数，更严格控制过弯误差
            error_factor = 1.0 - min(k_error * lateral_error, 0.4)
            
            # 组合速度
            desired_v = self.max_v * curvature_factor * error_factor
        
        # 3. 限制速度范围，确保最小速度
        desired_v = max(self.min_v, desired_v)
        desired_v = min(self.max_v, desired_v)
        
        return desired_v
    
    def calculate_feedforward(self, state):
        """计算前馈控制信号
        
        Args:
            state: 当前车辆状态
            
        Returns:
            dict: 包含前馈控制信号的字典
        """
        x, y, theta, v = state
        
        # 找到最近的路径点
        min_dist = float('inf')
        nearest_idx = 0
        for i, (px, py, _, _) in enumerate(self.path):
            dist = np.sqrt((x-px)**2 + (y-py)**2)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        
        # 获取当前路径点的曲率
        _, _, _, curvature = self.path[nearest_idx]
        
        return {
            'path_curvature': curvature,
            'nearest_idx': nearest_idx
        }
    
    def update(self, state, dt):
        # 计算误差
        error = self.calculate_error(state)
        
        # 计算期望速度：基于路径曲率
        desired_v = self.calculate_desired_velocity(state)
        
        # 计算前馈控制信号（包含路径曲率）
        feedforward = self.calculate_feedforward(state)
        
        # 计算控制命令：结合前馈和反馈控制
        cmd = self.controller.compute_control(state, error, desired_v, feedforward)
        
        # 更新状态
        new_state = self.kinematics.update(state, cmd, dt)
        
        return new_state, cmd

def generate_sin_path():
    path = []
    for x in np.arange(0, 30, 0.5):
        y = 3.0 * np.sin(0.5 * x)
        theta = np.arctan2(1.5 * np.cos(0.5 * x), 1.0)  # 路径切线方向
        path.append((x, y, theta))
    
    # 计算路径点的曲率
    path_with_curvature = []
    for i in range(len(path)):
        if i == 0 or i == len(path) - 1:
            # 端点曲率为0
            curvature = 0.0
        else:
            # 使用三点法计算曲率
            x_prev, y_prev, _ = path[i-1]
            x_curr, y_curr, _ = path[i]
            x_next, y_next, _ = path[i+1]
            
            # 计算向量
            dx1 = x_curr - x_prev
            dy1 = y_curr - y_prev
            dx2 = x_next - x_curr
            dy2 = y_next - y_curr
            
            # 计算曲率（简化版）
            # 曲率 = 2*(dx1*dy2 - dx2*dy1) / (|v1|*|v2|*|v1-v2|)
            cross = dx1 * dy2 - dx2 * dy1
            norm1 = np.sqrt(dx1**2 + dy1**2)
            norm2 = np.sqrt(dx2**2 + dy2**2)
            norm_diff = np.sqrt((dx1-dx2)**2 + (dy1-dy2)**2)
            
            if norm1 > 0.001 and norm2 > 0.001 and norm_diff > 0.001:
                curvature = 2.0 * cross / (norm1 * norm2 * norm_diff)
            else:
                curvature = 0.0
        
        # 添加曲率信息到路径点
        x, y, theta = path[i]
        path_with_curvature.append((x, y, theta, curvature))
    
    return path_with_curvature

def main():
    # 生成路径
    path = generate_sin_path()
    # 提取路径点的x, y坐标用于绘图
    path_coords = np.array([(px, py) for px, py, _, _ in path])
    
    # 初始化模型和控制器
    kinematics = AckermannKinematics()
    controller = LQRController()
    tracker = PathTracker(path, controller, kinematics)
    
    # 初始状态 [x, y, theta, v]，设置初始速度为最大速度1.5 m/s
    state = [0.0, 0.0, 0.0, 1.5]
    
    # 仿真参数
    dt = 0.1
    steps = 500
    
    # 存储实际轨迹
    actual_traj = [state[:2]]
    
    # 存储速度历史
    velocity_history = [state[3]]
    
    # 设置可视化
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
    
    # 路径跟踪可视化
    ax1.set_xlim(-5, 35)
    ax1.set_ylim(-5, 5)
    ax1.set_xlabel('X (m)')
    ax1.set_ylabel('Y (m)')
    ax1.set_title('AGV LQR Path Tracking Demo - Longitudinal Speed Control')
    ax1.grid(True)
    
    # 绘制期望路径
    ax1.plot(path_coords[:, 0], path_coords[:, 1], 'b-', label='Desired Path')
    
    # 初始化实际路径
    actual_line, = ax1.plot([], [], 'r-', label='Actual Path')
    
    # 初始化车辆和航向箭头
    vehicle = ax1.scatter([], [], c='g', s=200, marker='s', label='Vehicle')
    heading_line, = ax1.plot([], [], 'g-', linewidth=2)
    
    # 速度曲线可视化
    ax2.set_xlim(0, steps*dt)
    ax2.set_ylim(0, 2.0)  # 最大速度1.5 m/s，设置上限2.0 m/s
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Velocity (m/s)')
    ax2.set_title('AGV Velocity Profile (Max Speed: 1.5 m/s)')
    ax2.grid(True)
    
    # 绘制最大速度参考线
    ax2.axhline(y=1.5, color='r', linestyle='--', label='Max Velocity (1.5 m/s)')
    
    # 初始化速度曲线
    time_history = [0.0]
    velocity_line, = ax2.plot([], [], 'b-', label='Actual Velocity')
    
    ax1.legend()
    ax2.legend()
    
    def animate(i):
        nonlocal state
        
        # 更新状态
        state, cmd = tracker.update(state, dt)
        actual_traj.append(state[:2])
        velocity_history.append(state[3])
        time_history.append(i*dt)
        
        # 更新实际路径
        actual_np = np.array(actual_traj)
        actual_line.set_data(actual_np[:, 0], actual_np[:, 1])
        
        # 更新车辆位置
        vehicle.set_offsets([[state[0], state[1]]])
        
        # 更新航向箭头
        arrow_length = 1.0
        arrow_end_x = state[0] + arrow_length * np.cos(state[2])
        arrow_end_y = state[1] + arrow_length * np.sin(state[2])
        heading_line.set_data([state[0], arrow_end_x], [state[1], arrow_end_y])
        
        # 更新速度曲线
        velocity_line.set_data(time_history, velocity_history)
        
        return actual_line, vehicle, heading_line, velocity_line
    
    # 创建动画
    ani = animation.FuncAnimation(fig, animate, frames=steps, interval=50, blit=True)
    
    plt.tight_layout()
    plt.show()

if __name__ == '__main__':
    main()
