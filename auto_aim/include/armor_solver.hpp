#pragma once

#include "armor_detector.hpp"

#include <opencv2/opencv.hpp>

#include <vector>

namespace rm2027 {

struct ArmorPose {
    bool valid = false;
    cv::Vec3d tvec{0, 0, 0};  // 装甲板中心在相机坐标系下的位置（米）
    cv::Vec3d rvec{0, 0, 0};
    double reproj_error = 0.0;
};

// 装甲板 PnP 解算 + 0.1 s 运动预测
class ArmorSolver {
public:
    ArmorSolver(double fx = 1739.0, double fy = 1739.0, double cx = 320.0, double cy = 320.0);

    // 解算当前装甲板位姿；timestamp 单位秒
    bool solve(const Armor& armor, double timestamp, ArmorPose& pose);

    // 预测 dt 秒后装甲板中心的位置（相机坐标系，米）
    cv::Vec3d predictCenter(double dt) const;

    // 相机坐标系 3D 点投影到像素
    cv::Point2f project(const cv::Vec3d& p) const;

    // 欧拉角（度）：yaw / pitch / roll
    static cv::Vec3d eulerDeg(const cv::Vec3d& rvec);

    void reset();

private:
    cv::Mat K_;
    cv::Mat dist_;
    std::vector<cv::Point3f> object_points_;

    bool has_last_ = false;
    double last_time_ = 0.0;
    cv::Vec3d last_rvec_{0, 0, 0};
    cv::Vec3d last_tvec_{0, 0, 0};
    cv::Vec3d smooth_tvec_{0, 0, 0};
    cv::Vec3d velocity_{0, 0, 0};
};

}  // namespace rm2027
