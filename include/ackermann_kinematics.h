#ifndef ACKERMANN_KINEMATICS_H
#define ACKERMANN_KINEMATICS_H

#include "types.h"

/**
 * 阿克曼底盘运动学模型类
 */
class AckermannKinematics {
public:
    /**
     * 构造函数
     * @param wheelbase 轴距（m）
     * @param trackwidth 轮距（m）
     */
    AckermannKinematics(double wheelbase, double trackwidth);
    
    /**
     * 根据当前状态和控制命令更新车辆状态
     * @param state 当前车辆状态
     * @param cmd 控制命令
     * @param dt 时间步长（s）
     * @return 更新后的车辆状态
     */
    VehicleState updateState(const VehicleState& state, const ControlCommand& cmd, double dt);
    
    /**
     * 获取轴距
     * @return 轴距（m）
     */
    double getWheelbase() const;
    
    /**
     * 获取轮距
     * @return 轮距（m）
     */
    double getTrackwidth() const;
    
private:
    double wheelbase_;   // 轴距（m）
    double trackwidth_;  // 轮距（m）
};

#endif // ACKERMANN_KINEMATICS_H
