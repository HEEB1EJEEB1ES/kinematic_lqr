#include "path.h"
#include <cmath>
#include <algorithm>

Path::Path() {
    path_points_.clear();
}

void Path::generateTestPath() {
    // 生成一个正弦曲线路径作为测试
    path_points_.clear();
    
    double step = 0.5;  // 路径点间隔
    double length = 30.0;  // 路径总长度
    
    for (double x = 0.0; x <= length; x += step) {
        PathPoint point;
        point.x = x;
        // 生成正弦曲线，振幅为3m
        point.y = 3.0 * std::sin(x * 0.5);
        // 计算期望航向角
        double dy_dx = 3.0 * 0.5 * std::cos(x * 0.5);
        point.theta = std::atan2(dy_dx, 1.0);
        
        path_points_.push_back(point);
    }
}

const std::vector<PathPoint>& Path::getPathPoints() const {
    return path_points_;
}

int Path::findNearestPoint(const VehicleState& state) const {
    double min_dist = std::numeric_limits<double>::max();
    int nearest_index = 0;
    
    for (int i = 0; i < path_points_.size(); i++) {
        const PathPoint& point = path_points_[i];
        double dx = point.x - state.x;
        double dy = point.y - state.y;
        double dist = std::sqrt(dx * dx + dy * dy);
        
        if (dist < min_dist) {
            min_dist = dist;
            nearest_index = i;
        }
    }
    
    return nearest_index;
}

PathPoint Path::getPathPoint(int index) const {
    if (index >= 0 && index < path_points_.size()) {
        return path_points_[index];
    }
    // 返回最后一个点
    return path_points_.back();
}

int Path::size() const {
    return path_points_.size();
}
