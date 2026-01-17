#ifndef PATH_TRACKER_H
#define PATH_TRACKER_H

#include "path.h"
#include "lqr_controller.h"
#include "ackermann_kinematics.h"
#include "types.h"
#include <vector>

/**
 * 路径跟踪器类
 */
class PathTracker {
public:
    /**
     * 构造函数
     * @param path 期望路径
     * @param controller LQR控制器
     * @param kinematics 阿克曼运动学模型
     */
    PathTracker(const Path& path, const LQRController& controller, const AckermannKinematics& kinematics);
    
    /**
     * 设置初始状态
     * @param initial_state 初始状态
     */
    void setInitialState(const VehicleState& initial_state);
    
    /**
     * 更新路径跟踪
     * @param dt 时间步长（s）
     */
    void update(double dt);
    
    /**
     * 获取当前状态
     * @return 当前车辆状态
     */
    VehicleState getCurrentState() const;
    
    /**
     * 获取当前控制命令
     * @return 当前控制命令
     */
    ControlCommand getCurrentControlCommand() const;
    
    /**
     * 获取实际运行轨迹
     * @return 实际运行轨迹点列表
     */
    const std::vector<PathPoint>& getActualPath() const;
    
private:
    /**
     * 计算路径跟踪误差
     * @return 跟踪误差
     */
    TrackingError calculateTrackingError();
    
    const Path& path_;
    const LQRController& controller_;
    const AckermannKinematics& kinematics_;
    
    VehicleState current_state_;
    ControlCommand current_cmd_;
    std::vector<PathPoint> actual_path_;
    
    int nearest_point_index_;  // 当前最近路径点索引
    double desired_velocity_;  // 期望线速度（m/s）
};

#endif // PATH_TRACKER_H
