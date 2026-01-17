#include "path_tracker.h"
#include <cmath>
#include <iostream>

PathTracker::PathTracker(const Path& path, const LQRController& controller, const AckermannKinematics& kinematics)
    : path_(path), controller_(controller), kinematics_(kinematics),
      nearest_point_index_(0), desired_velocity_(2.0) {
    // 初始化当前状态为原点
    current_state_.x = 0.0;
    current_state_.y = 0.0;
    current_state_.theta = 0.0;
    current_state_.v = 0.0;
    
    // 初始化控制命令
    current_cmd_.steering_angle = 0.0;
    current_cmd_.acceleration = 0.0;
    
    // 清空实际路径
    actual_path_.clear();
}

void PathTracker::setInitialState(const VehicleState& initial_state) {
    current_state_ = initial_state;
    
    // 记录初始位置到实际路径
    PathPoint point;
    point.x = initial_state.x;
    point.y = initial_state.y;
    point.theta = initial_state.theta;
    actual_path_.push_back(point);
    
    // 查找初始最近路径点
    nearest_point_index_ = path_.findNearestPoint(initial_state);
}

void PathTracker::update(double dt) {
    // 计算路径跟踪误差
    TrackingError error = calculateTrackingError();
    
    // 使用LQR控制器计算控制命令
    current_cmd_ = controller_.computeControl(current_state_, error, desired_velocity_);
    
    // 使用运动学模型更新车辆状态
    current_state_ = kinematics_.updateState(current_state_, current_cmd_, dt);
    
    // 记录当前位置到实际路径
    PathPoint point;
    point.x = current_state_.x;
    point.y = current_state_.y;
    point.theta = current_state_.theta;
    actual_path_.push_back(point);
    
    // 更新最近路径点索引
    int new_nearest_index = path_.findNearestPoint(current_state_);
    // 防止索引回退，确保只向前跟踪
    if (new_nearest_index > nearest_point_index_) {
        nearest_point_index_ = new_nearest_index;
    }
}

VehicleState PathTracker::getCurrentState() const {
    return current_state_;
}

ControlCommand PathTracker::getCurrentControlCommand() const {
    return current_cmd_;
}

const std::vector<PathPoint>& PathTracker::getActualPath() const {
    return actual_path_;
}

TrackingError PathTracker::calculateTrackingError() {
    TrackingError error;
    
    // 获取当前最近的路径点
    PathPoint nearest_point = path_.getPathPoint(nearest_point_index_);
    
    // 计算横向误差（ lateral error ）
    // 横向误差是车辆位置到路径的垂直距离
    double dx = nearest_point.x - current_state_.x;
    double dy = nearest_point.y - current_state_.y;
    
    // 计算向量 (dx, dy) 在垂直于路径方向上的投影
    double path_dx = std::cos(nearest_point.theta);
    double path_dy = std::sin(nearest_point.theta);
    
    // 垂直于路径的单位向量
    double normal_dx = -path_dy;
    double normal_dy = path_dx;
    
    // 横向误差 = (dx, dy) · (normal_dx, normal_dy)
    error.lateral_error = dx * normal_dx + dy * normal_dy;
    
    // 计算航向误差（ heading error ）
    error.heading_error = nearest_point.theta - current_state_.theta;
    
    // 确保航向误差在 [-π, π] 范围内
    while (error.heading_error > M_PI) {
        error.heading_error -= 2.0 * M_PI;
    }
    while (error.heading_error < -M_PI) {
        error.heading_error += 2.0 * M_PI;
    }
    
    // 计算速度误差
    error.velocity_error = desired_velocity_ - current_state_.v;
    
    return error;
}
