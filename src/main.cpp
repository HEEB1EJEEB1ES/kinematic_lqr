#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include "ackermann_kinematics.h"
#include "lqr_controller.h"
#include "path_tracker.h"
#include "visualization.h"
#include "path.h"

int main() {
    // 初始化路径
    Path path;
    path.generateTestPath();
    
    // 初始化阿克曼底盘运动学模型
    AckermannKinematics kinematics(1.0, 0.5); // 轴距1.0m，轮距0.5m
    
    // 初始化LQR控制器
    LQRController lqrController;
    
    // 初始化路径跟踪器
    PathTracker tracker(path, lqrController, kinematics);
    
    // 初始化可视化模块
    Visualization visualization;
    
    // 设置初始状态
    VehicleState initialState;
    initialState.x = 0.0;
    initialState.y = 0.0;
    initialState.theta = 0.0;
    initialState.v = 0.0;
    
    tracker.setInitialState(initialState);
    
    // 开始路径跟踪
    double dt = 0.1; // 时间步长0.1s
    int steps = 500;  // 模拟500步
    
    for (int i = 0; i < steps; i++) {
        // 更新控制器
        tracker.update(dt);
        
        // 获取当前状态和控制量
        VehicleState currentState = tracker.getCurrentState();
        ControlCommand controlCmd = tracker.getCurrentControlCommand();
        
        // 可视化更新
        visualization.update(path, tracker.getActualPath(), currentState);
        
        // 打印状态信息
        if (i % 10 == 0) {
            std::cout << "Step " << i << ": "
                      << "x = " << currentState.x << ", "
                      << "y = " << currentState.y << ", "
                      << "theta = " << currentState.theta << ", "
                      << "v = " << currentState.v << ", "
                      << "steering = " << controlCmd.steering_angle << std::endl;
        }
        
        // 简单的延时，用于可视化效果
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    std::cout << "Path tracking completed!" << std::endl;
    return 0;
}
