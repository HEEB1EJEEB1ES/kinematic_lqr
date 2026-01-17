#ifndef TYPES_H
#define TYPES_H

#include <vector>

/**
 * 车辆状态结构体
 */
struct VehicleState {
    double x;      // x坐标（m）
    double y;      // y坐标（m）
    double theta;  // 航向角（rad）
    double v;      // 线速度（m/s）
};

/**
 * 控制命令结构体
 */
struct ControlCommand {
    double steering_angle;  // 前轮转向角（rad）
    double acceleration;    // 加速度（m/s²）
};

/**
 * 路径点结构体
 */
struct PathPoint {
    double x;      // x坐标（m）
    double y;      // y坐标（m）
    double theta;  // 期望航向角（rad）
};

/**
 * 路径跟踪误差结构体
 */
struct TrackingError {
    double lateral_error;   // 横向误差（m）
    double heading_error;   // 航向误差（rad）
    double velocity_error;  // 速度误差（m/s）
};

#endif // TYPES_H
