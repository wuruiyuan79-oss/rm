#pragma once

#include <opencv2/opencv.hpp>

#include <array>
#include <string>
#include <vector>

namespace rm2027 {

enum class ArmorColor { Red = 0, Blue = 1 };

// 单根灯条
struct LightBar {
    cv::Point2f center;
    std::array<cv::Point2f, 4> corners;  // TL, TR, BR, BL
    float width = 0.f;
    float height = 0.f;
    float area = 0.f;
    ArmorColor color = ArmorColor::Red;
    float color_score = 0.f;
};

// 一块装甲板（由左右两根灯条组成，四角点为灯条外侧四角）
struct Armor {
    std::array<cv::Point2f, 4> corners;  // TL, TR, BR, BL
    ArmorColor color = ArmorColor::Red;
    float digit_score = 0.f;  // 与数字 "3" 模板的 IoU
    float area = 0.f;
    cv::Point2f center;
};

struct DetectorParams {
    // 灯条候选
    int white_value_min = 235;   // 白色高亮核心：V 下限
    int white_saturation_max = 80;  // 白色高亮核心：S 上限
    int bright_value_min = 225;  // 高亮像素：V 下限
    int vertical_kernel = 15;    // 竖直开运算核高度
    float min_bar_height = 22.f;
    float max_bar_width = 90.f;
    float min_bar_aspect = 1.8f;  // 高 / 宽
    int ring_pad = 9;             // 颜色光晕采样环宽度
    float min_color_score = 0.10f;

    // 配对
    float max_height_diff = 0.35f;
    float max_y_center_diff = 0.35f;
    float min_dist_ratio = 1.2f;
    float max_dist_ratio = 3.2f;
    float max_tilt_deg = 25.f;
    float min_armor_aspect = 1.4f;
    float max_armor_aspect = 3.8f;

    // 数字 "3" 判定
    float digit_threshold = 0.5f;
};

class ArmorDetector {
public:
    // digit_template_path 为空或文件不存在时跳过数字模板校验
    explicit ArmorDetector(const std::string& digit_template_path = "", DetectorParams params = {});
    std::vector<Armor> detect(const cv::Mat& bgr) const;
    static const char* colorName(ArmorColor color);

private:
    DetectorParams params_;
    cv::Mat digit_template_;  // 48x64，0/255

    void collectBars(const cv::Mat& hsv, const cv::Mat& mask, std::vector<LightBar>& bars) const;
    float digitScore(const cv::Mat& warped) const;
};

// 在候选里挑一个装甲板：优先判断为数字 3 的，其次靠近上一帧位置的
const Armor* chooseArmor(const std::vector<Armor>& candidates, float digit_threshold,
                         const cv::Point2f* last_center);

}  // namespace rm2027
