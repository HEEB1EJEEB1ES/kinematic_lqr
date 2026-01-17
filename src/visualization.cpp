#include "visualization.h"
#include <cmath>
#include <opencv2/opencv.hpp>

Visualization::Visualization() 
    : window_width_(800), window_height_(600), scale_(50.0),  // 50像素/m
      window_name_("AGV Path Tracking") {
    // 初始化图像
    image_ = cv::Mat(window_height_, window_width_, CV_8UC3, cv::Scalar(255, 255, 255));
    
    // 设置图像偏移量，将原点居中显示
    offset_.x = window_width_ / 2;
    offset_.y = window_height_ / 2;
    
    // 创建可视化窗口
    cv::namedWindow(window_name_, cv::WINDOW_AUTOSIZE);
}

Visualization::~Visualization() {
    // 关闭窗口
    cv::destroyWindow(window_name_);
}

void Visualization::update(const Path& desired_path, const std::vector<PathPoint>& actual_path, const VehicleState& current_state) {
    // 清空图像
    image_ = cv::Mat(window_height_, window_width_, CV_8UC3, cv::Scalar(255, 255, 255));
    
    // 绘制坐标轴
    cv::line(image_, cv::Point(0, offset_.y), cv::Point(window_width_, offset_.y), cv::Scalar(0, 0, 0), 1);  // x轴
    cv::line(image_, cv::Point(offset_.x, 0), cv::Point(offset_.x, window_height_), cv::Scalar(0, 0, 0), 1);  // y轴
    
    // 绘制期望路径（蓝色）
    drawPath(image_, desired_path.getPathPoints(), cv::Scalar(255, 0, 0));
    
    // 绘制实际路径（红色）
    drawPath(image_, actual_path, cv::Scalar(0, 0, 255));
    
    // 绘制当前车辆位置和方向
    drawVehicle(image_, current_state);
    
    // 显示图像
    cv::imshow(window_name_, image_);
    
    // 等待10ms，以便图像显示
    cv::waitKey(10);
}

void Visualization::setWindowSize(int width, int height) {
    window_width_ = width;
    window_height_ = height;
    
    // 更新图像和偏移量
    image_ = cv::Mat(window_height_, window_width_, CV_8UC3, cv::Scalar(255, 255, 255));
    offset_.x = window_width_ / 2;
    offset_.y = window_height_ / 2;
}

void Visualization::setScale(double scale) {
    scale_ = scale;
}

void Visualization::drawVehicle(cv::Mat& img, const VehicleState& state) {
    // 转换车辆位置到图像坐标
    cv::Point2i center = worldToImage(state.x, state.y);
    
    // 车辆尺寸参数
    double vehicle_length = 2.0;  // 车辆长度（m）
    double vehicle_width = 1.0;   // 车辆宽度（m）
    
    // 计算车辆轮廓的四个角点
    double half_length = vehicle_length / 2.0;
    double half_width = vehicle_width / 2.0;
    
    // 车辆坐标系下的四个角点
    cv::Point2d points[4] = {
        cv::Point2d(half_length, half_width),
        cv::Point2d(half_length, -half_width),
        cv::Point2d(-half_length, -half_width),
        cv::Point2d(-half_length, half_width)
    };
    
    // 旋转并转换到图像坐标系
    cv::Point2i image_points[4];
    for (int i = 0; i < 4; i++) {
        double x = points[i].x * cos(state.theta) - points[i].y * sin(state.theta) + state.x;
        double y = points[i].x * sin(state.theta) + points[i].y * cos(state.theta) + state.y;
        image_points[i] = worldToImage(x, y);
    }
    
    // 绘制车辆轮廓
    for (int i = 0; i < 4; i++) {
        cv::line(img, image_points[i], image_points[(i+1)%4], cv::Scalar(0, 255, 0), 2);
    }
    
    // 绘制车辆航向箭头
    double arrow_length = 1.0;  // 箭头长度（m）
    cv::Point2d arrow_end;
    arrow_end.x = state.x + arrow_length * cos(state.theta);
    arrow_end.y = state.y + arrow_length * sin(state.theta);
    cv::arrowedLine(img, center, worldToImage(arrow_end.x, arrow_end.y), cv::Scalar(0, 255, 0), 2);
}

void Visualization::drawPath(cv::Mat& img, const std::vector<PathPoint>& path, const cv::Scalar& color) {
    if (path.empty()) {
        return;
    }
    
    // 绘制路径点连线
    for (int i = 0; i < path.size() - 1; i++) {
        cv::Point2i p1 = worldToImage(path[i].x, path[i].y);
        cv::Point2i p2 = worldToImage(path[i+1].x, path[i+1].y);
        cv::line(img, p1, p2, color, 2);
    }
    
    // 绘制路径点
    for (const auto& point : path) {
        cv::Point2i p = worldToImage(point.x, point.y);
        cv::circle(img, p, 2, color, -1);
    }
}

cv::Point2i Visualization::worldToImage(double world_x, double world_y) {
    // 转换世界坐标到图像坐标
    // 注意：图像坐标系的y轴向下，而世界坐标系的y轴向上，所以需要取反
    int image_x = static_cast<int>(world_x * scale_ + offset_.x);
    int image_y = static_cast<int>(-world_y * scale_ + offset_.y);
    
    return cv::Point2i(image_x, image_y);
}
