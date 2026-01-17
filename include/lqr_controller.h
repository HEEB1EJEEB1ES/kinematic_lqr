#ifndef LQR_CONTROLLER_H
#define LQR_CONTROLLER_H

#include "types.h"

/**
 * LQR控制器类
 */
class LQRController {
public:
    /**
     * 构造函数
     */
    LQRController();
    
    /**
     * 根据当前状态和跟踪误差计算控制命令
     * @param state 当前车辆状态
     * @param error 跟踪误差
     * @param desired_v 期望线速度（m/s）
     * @return 控制命令
     */
    ControlCommand computeControl(const VehicleState& state, const TrackingError& error, double desired_v);
    
    /**
     * 设置LQR控制器参数
     * @param Q 状态权重矩阵
     * @param R 控制权重矩阵
     */
    void setLQRParams(const double Q[3], const double R[2]);
    
private:
    /**
     * 求解Riccati方程，计算最优状态反馈增益K
     */
    void solveRiccatiEquation();
    
    double Q_[3];  // 状态权重矩阵 [横向误差, 航向误差, 速度误差]
    double R_[2];  // 控制权重矩阵 [转向角, 加速度]
    
    // LQR增益矩阵
    double K_[2][3];  // K[0][*]对应转向角增益，K[1][*]对应加速度增益
    
    double wheelbase_;  // 轴距（m），用于状态方程计算
};

#endif // LQR_CONTROLLER_H
