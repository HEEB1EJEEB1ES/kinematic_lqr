#include "ackermann_kinematics.h"
#include <cmath>

AckermannKinematics::AckermannKinematics(double wheelbase, double trackwidth) 
    : wheelbase_(wheelbase), trackwidth_(trackwidth) {
}

VehicleState AckermannKinematics::updateState(const VehicleState& state, const ControlCommand& cmd, double dt) {
    VehicleState new_state = state;
    
    // 更新线速度
    new_state.v += cmd.acceleration * dt;
    
    // 限制线速度，防止过大
    if (new_state.v > 5.0) {
        new_state.v = 5.0;
    } else if (new_state.v < 0.0) {
        new_state.v = 0.0;
    }
    
    // 计算角速度（阿克曼转向几何）
    double omega = 0.0;
    if (std::abs(cmd.steering_angle) > 0.001) {
        // 转弯半径 R = wheelbase / tan(steering_angle)
        double R = wheelbase_ / std::tan(cmd.steering_angle);
        omega = new_state.v / R;
    }
    
    // 更新航向角
    new_state.theta += omega * dt;
    
    // 确保航向角在 [-π, π] 范围内
    while (new_state.theta > M_PI) {
        new_state.theta -= 2.0 * M_PI;
    }
    while (new_state.theta < -M_PI) {
        new_state.theta += 2.0 * M_PI;
    }
    
    // 更新位置坐标
    new_state.x += new_state.v * std::cos(new_state.theta) * dt;
    new_state.y += new_state.v * std::sin(new_state.theta) * dt;
    
    return new_state;
}

double AckermannKinematics::getWheelbase() const {
    return wheelbase_;
}

double AckermannKinematics::getTrackwidth() const {
    return trackwidth_;
}
