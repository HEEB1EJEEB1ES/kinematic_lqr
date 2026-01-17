#include "lqr_controller.h"
#include <cmath>
#include <cstring>

LQRController::LQRController() {
    // 初始化默认权重矩阵
    Q_[0] = 1.0;  // 横向误差权重
    Q_[1] = 0.5;  // 航向误差权重
    Q_[2] = 0.1;  // 速度误差权重
    
    R_[0] = 0.5;  // 转向角权重
    R_[1] = 0.1;  // 加速度权重
    
    wheelbase_ = 1.0;  // 默认轴距1.0m
    
    // 预设LQR增益矩阵（基于经验值，实际应用中应通过Riccati方程求解）
    K_[0][0] = 1.0;   // 转向角对横向误差的增益
    K_[0][1] = 0.5;   // 转向角对航向误差的增益
    K_[0][2] = 0.0;   // 转向角对速度误差的增益
    
    K_[1][0] = 0.0;   // 加速度对横向误差的增益
    K_[1][1] = 0.0;   // 加速度对航向误差的增益
    K_[1][2] = 0.5;   // 加速度对速度误差的增益
    
    // 调用Riccati方程求解函数（实际应用中应启用）
    // solveRiccatiEquation();
}

ControlCommand LQRController::computeControl(const VehicleState& state, const TrackingError& error, double desired_v) {
    ControlCommand cmd;
    
    // 计算速度误差
    double velocity_error = desired_v - state.v;
    
    // 使用LQR增益计算控制命令
    // 控制命令 = -K * 误差向量
    cmd.steering_angle = - (K_[0][0] * error.lateral_error + 
                             K_[0][1] * error.heading_error + 
                             K_[0][2] * velocity_error);
    
    cmd.acceleration = - (K_[1][0] * error.lateral_error + 
                           K_[1][1] * error.heading_error + 
                           K_[1][2] * velocity_error);
    
    // 限制转向角，阿克曼底盘转向角通常限制在[-30°, 30°]之间
    double max_steering_angle = M_PI / 6.0;  // 30°
    if (cmd.steering_angle > max_steering_angle) {
        cmd.steering_angle = max_steering_angle;
    } else if (cmd.steering_angle < -max_steering_angle) {
        cmd.steering_angle = -max_steering_angle;
    }
    
    // 限制加速度，防止过大
    double max_acceleration = 1.0;  // 最大加速度1.0m/s²
    if (cmd.acceleration > max_acceleration) {
        cmd.acceleration = max_acceleration;
    } else if (cmd.acceleration < -max_acceleration) {
        cmd.acceleration = -max_acceleration;
    }
    
    return cmd;
}

void LQRController::setLQRParams(const double Q[3], const double R[2]) {
    memcpy(Q_, Q, 3 * sizeof(double));
    memcpy(R_, R, 2 * sizeof(double));
    
    // 重新求解Riccati方程
    // solveRiccatiEquation();
}

void LQRController::solveRiccatiEquation() {
    // 简化实现：使用预设增益，实际应用中应实现完整的Riccati方程求解
    // 这里提供一个简化的迭代求解方法框架
    
    /*
    // 系统状态矩阵A (3x3)
    double A[3][3] = {
        {0.0, state.v, 0.0},
        {0.0, 0.0, state.v},
        {0.0, 0.0, 0.0}
    };
    
    // 系统输入矩阵B (3x2)
    double B[3][2] = {
        {0.0, 0.0},
        {state.v / wheelbase_, 0.0},
        {0.0, 1.0}
    };
    
    // 初始化P矩阵为Q矩阵
    double P[3][3];
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            P[i][j] = (i == j) ? Q_[i] : 0.0;
        }
    }
    
    // 迭代求解Riccati方程
    double tolerance = 1e-6;
    double max_iterations = 1000;
    double error = 1e10;
    int iteration = 0;
    
    while (error > tolerance && iteration < max_iterations) {
        // 实现Riccati方程迭代求解...
        // 这里省略具体实现，实际应用中需要完整的矩阵运算
        
        iteration++;
    }
    
    // 计算LQR增益K = (R + B^T P B)^-1 B^T P A
    // 这里省略矩阵求逆和乘法运算
    */
    
    // 实际应用中，建议使用专业的线性代数库（如Eigen）来实现Riccati方程求解
}
