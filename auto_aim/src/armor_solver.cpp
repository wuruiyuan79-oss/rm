#include "armor_solver.hpp"

#include <cmath>
#include <limits>

namespace rm2027 {

namespace {
constexpr double kHalfWidth = 0.0675;   // 13.5 cm / 2
constexpr double kHalfHeight = 0.028;   // 5.6 cm / 2

// 把旋转向量规范到 [-pi, pi]
double rotationAngle(const cv::Vec3d& a, const cv::Vec3d& b) {
    cv::Mat Ra, Rb;
    cv::Rodrigues(cv::Mat(a), Ra);
    cv::Rodrigues(cv::Mat(b), Rb);
    const cv::Mat R = Ra.t() * Rb;
    const double trace = R.at<double>(0, 0) + R.at<double>(1, 1) + R.at<double>(2, 2);
    const double c = std::max(-1.0, std::min(1.0, (trace - 1.0) * 0.5));
    return std::acos(c);
}

cv::Vec3d normalizeRvec(const cv::Vec3d& rvec) {
    cv::Mat R;
    cv::Rodrigues(cv::Mat(rvec), R);
    cv::Vec3d out;
    cv::Rodrigues(R, out);
    return out;
}
}  // namespace

ArmorSolver::ArmorSolver(double fx, double fy, double cx, double cy) {
    K_ = (cv::Mat_<double>(3, 3) << fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0);
    dist_ = cv::Mat::zeros(1, 5, CV_64F);
    object_points_ = {
        cv::Point3f(static_cast<float>(-kHalfWidth), static_cast<float>(-kHalfHeight), 0.f),
        cv::Point3f(static_cast<float>(kHalfWidth), static_cast<float>(-kHalfHeight), 0.f),
        cv::Point3f(static_cast<float>(kHalfWidth), static_cast<float>(kHalfHeight), 0.f),
        cv::Point3f(static_cast<float>(-kHalfWidth), static_cast<float>(kHalfHeight), 0.f),
    };
}

void ArmorSolver::reset() {
    has_last_ = false;
    velocity_ = cv::Vec3d(0, 0, 0);
    smooth_tvec_ = cv::Vec3d(0, 0, 0);
}

bool ArmorSolver::solve(const Armor& armor, double timestamp, ArmorPose& pose) {
    pose = ArmorPose{};
    std::vector<cv::Point2f> image_points(armor.corners.begin(), armor.corners.end());

    // IPPE 会给出平面目标的两个解，选与上一帧最连续的那个，避免翻转跳变
    std::vector<cv::Vec3d> rvecs, tvecs;
    std::vector<double> errors;
    int solutions = 0;
    try {
        solutions = cv::solvePnPGeneric(object_points_, image_points, K_, dist_, rvecs, tvecs, false,
                                        cv::SOLVEPNP_IPPE, cv::noArray(), cv::noArray(), errors);
    } catch (const cv::Exception&) {
        return false;
    }
    if (solutions <= 0) return false;

    int best = -1;
    double best_cost = std::numeric_limits<double>::max();
    for (int i = 0; i < solutions; ++i) {
        cv::Vec3d t = tvecs[i];
        if (t[2] < 0.05 || t[2] > 20.0) continue;
        const double err = i < static_cast<int>(errors.size()) ? errors[i] : 0.0;
        double cost = err;
        if (has_last_) {
            cost += 100.0 * cv::norm(t - last_tvec_) +
                    30.0 * rotationAngle(rvecs[i], last_rvec_);
        }
        if (cost < best_cost) {
            best_cost = cost;
            best = i;
        }
    }
    if (best < 0) return false;

    cv::Vec3d rvec = normalizeRvec(rvecs[best]);
    const cv::Vec3d tvec = tvecs[best];

    // 重投影误差检查
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points_, rvec, tvec, K_, dist_, projected);
    double err = 0.0;
    for (size_t i = 0; i < projected.size(); ++i) {
        err += cv::norm(projected[i] - image_points[i]);
    }
    err /= static_cast<double>(projected.size());
    if (err > 15.0) return false;

    pose.valid = true;
    pose.rvec = rvec;
    pose.tvec = tvec;
    pose.reproj_error = err;

    // 平滑位置与速度估计
    if (has_last_) {
        const double dt = timestamp - last_time_;
        smooth_tvec_ = 0.5 * tvec + 0.5 * last_tvec_;
        if (dt > 0.0 && dt < 0.5) {
            const cv::Vec3d raw_velocity = (smooth_tvec_ - last_tvec_) / dt;
            const double speed = cv::norm(raw_velocity);
            if (speed < 15.0) {
                velocity_ = 0.6 * velocity_ + 0.4 * raw_velocity;
            } else {
                velocity_ *= 0.5;
            }
        } else if (dt >= 0.5) {
            velocity_ = cv::Vec3d(0, 0, 0);
        }
    } else {
        smooth_tvec_ = tvec;
        velocity_ = cv::Vec3d(0, 0, 0);
    }

    has_last_ = true;
    last_time_ = timestamp;
    last_rvec_ = rvec;
    last_tvec_ = tvec;
    return true;
}

cv::Vec3d ArmorSolver::predictCenter(double dt) const {
    return smooth_tvec_ + velocity_ * dt;
}

cv::Point2f ArmorSolver::project(const cv::Vec3d& p) const {
    const double z = std::max(1e-6, p[2]);
    const double u = K_.at<double>(0, 0) * p[0] / z + K_.at<double>(0, 2);
    const double v = K_.at<double>(1, 1) * p[1] / z + K_.at<double>(1, 2);
    return cv::Point2f(static_cast<float>(u), static_cast<float>(v));
}

cv::Vec3d ArmorSolver::eulerDeg(const cv::Vec3d& rvec) {
    cv::Mat R;
    cv::Rodrigues(cv::Mat(rvec), R);
    const double rad = 180.0 / CV_PI;
    // R = Ry(yaw) * Rx(pitch) * Rz(roll)，相机坐标 X 右 Y 下 Z 前
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, -R.at<double>(1, 2))));
    const double roll = std::atan2(R.at<double>(1, 0), R.at<double>(1, 1));
    const double yaw = std::atan2(R.at<double>(0, 2), R.at<double>(2, 2));
    return cv::Vec3d(yaw * rad, pitch * rad, roll * rad);
}

}  // namespace rm2027
