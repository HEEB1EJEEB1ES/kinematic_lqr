#ifndef VISUALIZATION_H
#define VISUALIZATION_H

#include <opencv2/opencv.hpp>
#include "path.h"
#include "types.h"

/**
 * 可视化类，用于实时显示AGV的实际运行轨迹与期望轨迹的对比
 */
class Visualization {
public:
    /**
     * 构造函数
     */
    Visualization();
    
    /**
     * 析构函数
     */
    ~Visualization();
    
    /**
     * 更新可视化
     * @param desired_path 期望路径
     * @param actual_path 实际路径
     * @param current_state 当前车辆状态
     */
    void update(const Path& desired_path, const std::vector<PathPoint>& actual_path, const VehicleState& current_state);
    
    /**
     * 设置可视化窗口大小
     * @param width 窗口宽度（像素）
     * @param height 窗口高度（像素）
     */
    void setWindowSize(int width, int height);
    
    /**
     * 设置可视化缩放比例
     * @param scale 缩放比例（像素/m）
     */
    void setScale(double scale);
    
private:
    /**
     * 绘制车辆
     * @param img 图像
     * @param state 车辆状态
     */
    void drawVehicle(cv::Mat& img, const VehicleState& state);
    
    /**
     * 绘制路径
     * @param img 图像
     * @param path 路径点列表
     * @param color 颜色
     */
    void drawPath(cv::Mat& img, const std::vector<PathPoint>& path, const cv::Scalar& color);
    
    /**
     * 将世界坐标转换为图像坐标
     * @param world_x 世界坐标x（m）
     * @param world_y 世界坐标y（m）
     * @return 图像坐标（像素）
     */
    cv::Point2i worldToImage(double world_x, double world_y);
    
    cv::Mat image_;          // 可视化图像
    int window_width_;       // 窗口宽度（像素）
    int window_height_;      // 窗口高度（像素）
    double scale_;           // 缩放比例（像素/m）
    cv::Point2i offset_;     // 图像偏移量（像素）
    const std::string window_name_; // 窗口名称
};

#endif // VISUALIZATION_H
