#include "armor_detector.hpp"
#include "armor_solver.hpp"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#ifndef AUTO_AIM_TEMPLATE_PATH
#define AUTO_AIM_TEMPLATE_PATH "assets/template3.png"
#endif

namespace {

void printUsage(const char* prog) {
    std::cout << "用法: " << prog << " <视频路径> [选项]\n"
              << "选项:\n"
              << "  --flip-v              对输入画面做垂直翻转（视频带 flipV 标记时使用）\n"
              << "  --no-display          不弹出显示窗口（无图形环境测试用）\n"
              << "  --save <路径>         把带标注的画面另存为视频\n"
              << "  --template <路径>     数字 3 模板图片（默认 assets/template3.png）\n"
              << "  --help                显示帮助\n";
}

void drawText(cv::Mat& img, const std::string& text, cv::Point org, const cv::Scalar& color,
              double scale) {
    const int thickness = 2;
    int baseline = 0;
    const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
    cv::Rect box(org.x - 3, org.y - size.height - 3, size.width + 6, size.height + baseline + 8);
    box &= cv::Rect(0, 0, img.cols, img.rows);
    if (box.width > 0 && box.height > 0) {
        cv::Mat roi = img(box);
        roi *= 0.35;
    }
    cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
}

}  // namespace

int main(int argc, char** argv) {
    std::string video_path;
    std::string output_path;
    std::string template_path = AUTO_AIM_TEMPLATE_PATH;
    bool flip_v = false;
    bool no_display = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--flip-v") {
            flip_v = true;
        } else if (arg == "--no-display") {
            no_display = true;
        } else if (arg == "--save" && i + 1 < argc) {
            output_path = argv[++i];
        } else if (arg == "--template" && i + 1 < argc) {
            template_path = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else if (video_path.empty()) {
            video_path = arg;
        } else {
            std::cerr << "未知参数: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    if (video_path.empty()) {
        printUsage(argv[0]);
        return 1;
    }

    cv::VideoCapture cap(video_path);
    if (!cap.isOpened()) {
        std::cerr << "无法打开视频: " << video_path << "\n";
        return 1;
    }
    double fps = cap.get(cv::CAP_PROP_FPS);
    if (fps <= 0.0) fps = 30.0;
    const int frame_w = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    const int frame_h = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    std::cout << "输入: " << video_path << "  " << frame_w << "x" << frame_h << "  " << fps << " fps\n";

    rm2027::ArmorDetector detector(template_path);
    rm2027::ArmorSolver solver;

    cv::VideoWriter writer;
    if (!output_path.empty()) {
        writer.open(output_path, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps,
                    cv::Size(frame_w, frame_h));
        if (!writer.isOpened()) {
            std::cerr << "无法写入视频: " << output_path << "\n";
            return 1;
        }
    }

    const std::string window = "RM2027 Auto Aim";
    int frame_idx = 0;
    int detected_frames = 0;
    int digit3_frames = 0;
    bool has_last = false;
    cv::Point2f last_center;

    while (true) {
        cv::Mat frame;
        if (!cap.read(frame) || frame.empty()) break;
        if (flip_v) {
            cv::flip(frame, frame, 0);
        }

        const double timestamp = frame_idx / fps;
        const std::vector<rm2027::Armor> candidates = detector.detect(frame);
        const rm2027::Armor* armor = rm2027::chooseArmor(
            candidates, 0.5f, has_last ? &last_center : nullptr);

        rm2027::ArmorPose pose;
        if (armor != nullptr) {
            ++detected_frames;
            if (armor->digit_score >= 0.5f) ++digit3_frames;

            if (solver.solve(*armor, timestamp, pose)) {
                has_last = true;
                last_center = armor->center;

                // 1) 绿色空心四边形识别框（四个角点为灯条外侧四角）
                std::vector<cv::Point> quad;
                quad.reserve(4);
                for (const auto& c : armor->corners) quad.emplace_back(cvRound(c.x), cvRound(c.y));
                cv::polylines(frame, quad, true, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

                // 2) 红/蓝字样（带底色的标签，保证清晰）
                const cv::Scalar label_bg = (armor->color == rm2027::ArmorColor::Blue)
                                                ? cv::Scalar(255, 120, 0)
                                                : cv::Scalar(0, 0, 255);
                const char* name = rm2027::ArmorDetector::colorName(armor->color);
                int baseline = 0;
                const cv::Size ts = cv::getTextSize(name, cv::FONT_HERSHEY_SIMPLEX, 0.9, 2, &baseline);
                const int top_y = static_cast<int>(std::min(armor->corners[0].y, armor->corners[1].y));
                const int lx = std::max(4, std::min(frame.cols - ts.width - 16,
                                                    static_cast<int>(armor->center.x) - ts.width / 2));
                const int ly = std::max(ts.height + 12, std::min(frame.rows - 8, top_y - 12));
                cv::rectangle(frame, cv::Rect(lx - 6, ly - ts.height - 6, ts.width + 12,
                                              ts.height + baseline + 12),
                              label_bg, cv::FILLED);
                cv::putText(frame, name, cv::Point(lx, ly), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                            cv::Scalar(255, 255, 255), 2, cv::LINE_AA);

                // 3) PnP 解算数值
                const cv::Vec3d euler = rm2027::ArmorSolver::eulerDeg(pose.rvec);
                char buf[160];
                std::snprintf(buf, sizeof(buf), "PnP t: (%.3f, %.3f, %.3f) m", pose.tvec[0], pose.tvec[1],
                              pose.tvec[2]);
                drawText(frame, buf, cv::Point(8, 28), cv::Scalar(255, 255, 0), 0.55);
                std::snprintf(buf, sizeof(buf), "yaw %.1f  pitch %.1f  roll %.1f deg", euler[0], euler[1],
                              euler[2]);
                drawText(frame, buf, cv::Point(8, 54), cv::Scalar(255, 255, 0), 0.55);
                std::snprintf(buf, sizeof(buf), "rvec: (%.3f, %.3f, %.3f)", pose.rvec[0], pose.rvec[1],
                              pose.rvec[2]);
                drawText(frame, buf, cv::Point(8, 80), cv::Scalar(255, 255, 0), 0.5);
                std::snprintf(buf, sizeof(buf), "reproj error: %.2f px", pose.reproj_error);
                drawText(frame, buf, cv::Point(8, 104), cv::Scalar(255, 255, 0), 0.5);

                // 4) 预测 0.1 s 后的中心点（红色空心圆）
                const cv::Vec3d predicted = solver.predictCenter(0.1);
                const cv::Point2f predicted_px = solver.project(predicted);
                cv::circle(frame, predicted_px, 10, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
                std::snprintf(buf, sizeof(buf), "pred(0.1s): (%.3f, %.3f, %.3f) m", predicted[0],
                              predicted[1], predicted[2]);
                drawText(frame, buf, cv::Point(8, 130), cv::Scalar(0, 0, 255), 0.5);

                // 当前中心点
                cv::circle(frame, armor->center, 3, cv::Scalar(0, 255, 255), cv::FILLED, cv::LINE_AA);
            }
        }

        if (!no_display) {
            cv::imshow(window, frame);
            const int key = cv::waitKey(1);
            if (key == 27 || key == 'q' || key == 'Q') break;
        }
        if (writer.isOpened()) writer.write(frame);
        ++frame_idx;
    }

    cap.release();
    if (writer.isOpened()) writer.release();
    if (!no_display) cv::destroyAllWindows();

    std::cout << "处理完成: 帧数=" << frame_idx << " 检测到装甲板=" << detected_frames
              << " 其中数字3匹配=" << digit3_frames << "\n";
    return 0;
}
