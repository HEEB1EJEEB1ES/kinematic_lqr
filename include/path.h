#ifndef PATH_H
#define PATH_H

#include <vector>
#include "types.h"

/**
 * 路径类，用于生成和管理AGV的期望路径
 */
class Path {
public:
    /**
     * 构造函数
     */
    Path();
    
    /**
     * 生成测试路径
     */
    void generateTestPath();
    
    /**
     * 获取路径点列表
     * @return 路径点列表
     */
    const std::vector<PathPoint>& getPathPoints() const;
    
    /**
     * 根据当前位置查找最近的路径点
     * @param state 当前车辆状态
     * @return 最近路径点的索引
     */
    int findNearestPoint(const VehicleState& state) const;
    
    /**
     * 获取指定索引的路径点
     * @param index 路径点索引
     * @return 路径点
     */
    PathPoint getPathPoint(int index) const;
    
    /**
     * 获取路径长度
     * @return 路径点数量
     */
    int size() const;
    
private:
    std::vector<PathPoint> path_points_;  // 路径点列表
};

#endif // PATH_H
