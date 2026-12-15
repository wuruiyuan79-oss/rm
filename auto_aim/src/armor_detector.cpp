#include "armor_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rm2027 {

namespace {

using Quad = std::array<cv::Point2f, 4>;

// 把四个点排成 TL, TR, BR, BL
Quad orderCorners(const cv::RotatedRect& rect) {
    cv::Point2f pts[4];
    rect.points(pts);
    std::array<cv::Point2f, 4> q{pts[0], pts[1], pts[2], pts[3]};
    std::sort(q.begin(), q.end(), [](const cv::Point2f& a, const cv::Point2f& b) {
        return a.x + a.y < b.x + b.y;
    });
    const cv::Point2f tl = q[0];
    const cv::Point2f br = q[3];
    const std::array<cv::Point2f, 2> mid{q[1], q[2]};
    cv::Point2f tr, bl;
    if ((mid[0].y - mid[0].x) < (mid[1].y - mid[1].x)) {
        tr = mid[0];
        bl = mid[1];
    } else {
        tr = mid[1];
        bl = mid[0];
    }
    return {tl, tr, br, bl};
}

float dist(const cv::Point2f& a, const cv::Point2f& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

cv::Mat makeRedMask(const cv::Mat& hsv) {
    cv::Mat low, high, out;
    cv::inRange(hsv, cv::Scalar(0, 110, 110), cv::Scalar(20, 255, 255), low);
    cv::inRange(hsv, cv::Scalar(160, 110, 110), cv::Scalar(179, 255, 255), high);
    cv::bitwise_or(low, high, out);
    return out;
}

cv::Mat makeBlueMask(const cv::Mat& hsv) {
    cv::Mat out;
    cv::inRange(hsv, cv::Scalar(90, 110, 110), cv::Scalar(140, 255, 255), out);
    return out;
}

}  // namespace

ArmorDetector::ArmorDetector(const std::string& digit_template_path, DetectorParams params)
    : params_(params) {
    if (!digit_template_path.empty()) {
        cv::Mat tpl = cv::imread(digit_template_path, cv::IMREAD_GRAYSCALE);
        if (!tpl.empty()) {
            cv::resize(tpl, tpl, cv::Size(48, 64), 0, 0, cv::INTER_AREA);
            cv::threshold(tpl, digit_template_, 100, 255, cv::THRESH_BINARY);
        }
    }
}

const char* ArmorDetector::colorName(ArmorColor color) {
    return color == ArmorColor::Blue ? "blue" : "red";
}

void ArmorDetector::collectBars(const cv::Mat& hsv, const cv::Mat& mask,
                                std::vector<LightBar>& bars) const {
    cv::Mat labels, stats, centroids;
    const int n = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
    const int pad = params_.ring_pad;
    const cv::Mat kernel =
        cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2 * pad + 1, 2 * pad + 1));

    for (int i = 1; i < n; ++i) {
        const int x = stats.at<int>(i, cv::CC_STAT_LEFT);
        const int y = stats.at<int>(i, cv::CC_STAT_TOP);
        const int w = stats.at<int>(i, cv::CC_STAT_WIDTH);
        const int h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);

        if (h < params_.min_bar_height || w > params_.max_bar_width) continue;
        if (static_cast<float>(h) / std::max(1, w) < params_.min_bar_aspect) continue;

        const int x0 = std::max(0, x - pad);
        const int y0 = std::max(0, y - pad);
        const int x1 = std::min(hsv.cols, x + w + pad);
        const int y1 = std::min(hsv.rows, y + h + pad);

        // 局部连通域掩码与颜色光晕环
        cv::Mat local = (labels(cv::Rect(x0, y0, x1 - x0, y1 - y0)) == i);
        cv::Mat dilated;
        cv::dilate(local, dilated, kernel);
        cv::Mat ring = (dilated > 0) & (local == 0);
        const int total = cv::countNonZero(ring);
        if (total <= 0) continue;

        const cv::Mat hsv_roi = hsv(cv::Rect(x0, y0, x1 - x0, y1 - y0));
        const cv::Mat blue = makeBlueMask(hsv_roi) & ring;
        const cv::Mat red = makeRedMask(hsv_roi) & ring;
        const float blue_score = static_cast<float>(cv::countNonZero(blue)) / total;
        const float red_score = static_cast<float>(cv::countNonZero(red)) / total;
        if (std::max(blue_score, red_score) < params_.min_color_score) continue;

        std::vector<cv::Point> points;
        cv::findNonZero(local, points);
        if (points.size() < 4) continue;
        for (auto& p : points) p += cv::Point(x0, y0);
        const cv::RotatedRect rect = cv::minAreaRect(points);

        LightBar bar;
        bar.center = rect.center;
        bar.corners = orderCorners(rect);
        bar.width = rect.size.width;
        bar.height = rect.size.height;
        if (bar.width > bar.height) std::swap(bar.width, bar.height);
        bar.area = static_cast<float>(area);
        bar.color = (blue_score >= red_score) ? ArmorColor::Blue : ArmorColor::Red;
        bar.color_score = std::max(blue_score, red_score);
        bars.push_back(bar);
    }
}

float ArmorDetector::digitScore(const cv::Mat& warped) const {
    if (digit_template_.empty()) return 0.f;
    const int w = warped.cols;
    const int h = warped.rows;
    const int x0 = static_cast<int>(w * 0.20f);
    const int x1 = static_cast<int>(w * 0.80f);
    cv::Mat roi;
    cv::cvtColor(warped(cv::Rect(x0, 0, x1 - x0, h)), roi, cv::COLOR_BGR2HSV);

    cv::Mat white;
    cv::inRange(roi, cv::Scalar(0, 0, 190), cv::Scalar(179, 90, 255), white);
    cv::morphologyEx(white, white, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(white, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return 0.f;

    const auto it = std::max_element(contours.begin(), contours.end(),
                                     [](const auto& a, const auto& b) {
                                         return cv::contourArea(a) < cv::contourArea(b);
                                     });
    const cv::Rect box = cv::boundingRect(*it);
    if (box.width < 8 || box.height < 8) return 0.f;

    cv::Mat mask = cv::Mat::zeros(box.height, box.width, CV_8U);
    cv::drawContours(mask, std::vector<std::vector<cv::Point>>{*it}, -1, cv::Scalar(255), -1,
                     8, cv::noArray(), 0, cv::Point(-box.x, -box.y));
    cv::Mat norm;
    cv::resize(mask, norm, cv::Size(48, 64), 0, 0, cv::INTER_AREA);
    cv::threshold(norm, norm, 100, 255, cv::THRESH_BINARY);

    const int inter = cv::countNonZero((norm > 0) & (digit_template_ > 0));
    const int uni = cv::countNonZero((norm > 0) | (digit_template_ > 0));
    return uni > 0 ? static_cast<float>(inter) / static_cast<float>(uni) : 0.f;
}

std::vector<Armor> ArmorDetector::detect(const cv::Mat& bgr) const {
    std::vector<Armor> armors;
    if (bgr.empty()) return armors;

    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    std::vector<LightBar> bars;

    // 1) 白色高亮核心
    cv::Mat white;
    cv::inRange(hsv, cv::Scalar(0, 0, params_.white_value_min),
                cv::Scalar(179, params_.white_saturation_max, 255), white);
    cv::morphologyEx(white, white, cv::MORPH_CLOSE,
                     cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)));
    collectBars(hsv, white, bars);

    // 2) 高亮像素 + 竖直开运算（红/橙灯条核心不一定够白）
    cv::Mat bright;
    cv::inRange(hsv, cv::Scalar(0, 0, params_.bright_value_min), cv::Scalar(179, 255, 255), bright);
    cv::morphologyEx(bright, bright, cv::MORPH_OPEN,
                     cv::getStructuringElement(cv::MORPH_RECT,
                                               cv::Size(1, params_.vertical_kernel)));
    collectBars(hsv, bright, bars);

    // 去重：中心相近时保留面积大的
    std::sort(bars.begin(), bars.end(),
              [](const LightBar& a, const LightBar& b) { return a.area > b.area; });
    std::vector<LightBar> dedup;
    for (const auto& b : bars) {
        bool dup = false;
        for (const auto& d : dedup) {
            if (std::abs(b.center.x - d.center.x) < 15.f &&
                std::abs(b.center.y - d.center.y) < 25.f) {
                dup = true;
                break;
            }
        }
        if (!dup) dedup.push_back(b);
    }

    // 配对
    const cv::Size warp_size(270, 112);
    const std::array<cv::Point2f, 4> dst = {
        cv::Point2f(0, 0), cv::Point2f(warp_size.width - 1, 0),
        cv::Point2f(warp_size.width - 1, warp_size.height - 1),
        cv::Point2f(0, warp_size.height - 1)};

    for (size_t i = 0; i < dedup.size(); ++i) {
        for (size_t j = i + 1; j < dedup.size(); ++j) {
            const LightBar* left = &dedup[i];
            const LightBar* right = &dedup[j];
            if (left->color != right->color) continue;
            if (left->center.x > right->center.x) std::swap(left, right);

            const float hm = (left->height + right->height) * 0.5f;
            if (std::abs(left->height - right->height) / hm > params_.max_height_diff) continue;
            if (std::abs(left->center.y - right->center.y) > params_.max_y_center_diff * hm) continue;

            const float dx = right->center.x - left->center.x;
            if (dx < params_.min_dist_ratio * hm || dx > params_.max_dist_ratio * hm) continue;
            const float tilt = std::atan2(std::abs(right->center.y - left->center.y), dx) * 180.f / CV_PI;
            if (tilt > params_.max_tilt_deg) continue;

            Armor armor;
            armor.corners = {left->corners[0], right->corners[1], right->corners[2], left->corners[3]};
            armor.color = left->color;
            armor.area = left->area + right->area;
            armor.center = (armor.corners[0] + armor.corners[2]) * 0.5f;

            const float top = dist(armor.corners[0], armor.corners[1]);
            const float bottom = dist(armor.corners[3], armor.corners[2]);
            const float left_h = dist(armor.corners[0], armor.corners[3]);
            const float right_h = dist(armor.corners[1], armor.corners[2]);
            const float width = (top + bottom) * 0.5f;
            const float height = (left_h + right_h) * 0.5f;
            const float aspect = width / std::max(1.f, height);
            if (aspect < params_.min_armor_aspect || aspect > params_.max_armor_aspect) continue;

            cv::Mat M = cv::getPerspectiveTransform(armor.corners.data(), dst.data());
            cv::Mat warped;
            cv::warpPerspective(bgr, warped, M, warp_size);
            armor.digit_score = digitScore(warped);
            armors.push_back(armor);
        }
    }
    return armors;
}

const Armor* chooseArmor(const std::vector<Armor>& candidates, float digit_threshold,
                         const cv::Point2f* last_center) {
    if (candidates.empty()) return nullptr;

    std::vector<const Armor*> pool;
    for (const auto& c : candidates) {
        if (c.digit_score >= digit_threshold) pool.push_back(&c);
    }
    if (pool.empty()) {
        for (const auto& c : candidates) pool.push_back(&c);
    }

    if (last_center != nullptr) {
        // 优先离上一帧近的（同一块装甲板）
        const Armor* best = nullptr;
        float best_d = std::numeric_limits<float>::max();
        for (const Armor* c : pool) {
            const float d = dist(c->center, *last_center);
            if (d < best_d) {
                best_d = d;
                best = c;
            }
        }
        if (best != nullptr && best_d < 180.f) return best;
    }

    return *std::max_element(pool.begin(), pool.end(), [](const Armor* a, const Armor* b) {
        if (a->digit_score != b->digit_score) return a->digit_score < b->digit_score;
        return a->area < b->area;
    });
}

}  // namespace rm2027
