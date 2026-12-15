# RM2027 自瞄组考核 · 装甲板识别与位姿解算

C++17 + OpenCV 的 640×640 视频自瞄程序：识别 RMU2026 3 号小装甲板、区分红蓝、
PnP 解算位姿并预测 0.1 s 后的中心位置。

## 目录结构

```text
auto_aim/
├── CMakeLists.txt
├── README.md
├── assets/template3.png        # 数字 "3" 模板（48x64，二值图）
├── docs/
│   └── sample_red.jpg / sample_blue.jpg
├── include/
│   ├── armor_detector.hpp      # 灯条/装甲板检测
│   └── armor_solver.hpp        # PnP 解算 + 运动预测
└── src/
    ├── armor_detector.cpp
    ├── armor_solver.cpp
    └── main.cpp
```

## 环境与依赖

- Ubuntu 22.04
- C++17（g++ 11）
- CMake ≥ 3.16
- OpenCV 4.x：`sudo apt install -y libopencv-dev cmake build-essential`

## 编译

```bash
cd auto_aim
cmake -B build -S .
cmake --build build -j
```

**编译产物（可执行文件）**：`auto_aim/build/auto_aim`

## 运行

```bash
./build/auto_aim <视频路径> [选项]
```

| 选项 | 说明 |
| --- | --- |
| `--flip-v` | 对输入画面做垂直翻转（测试视频带 `flipV` 标记时可用） |
| `--save <路径>` | 把带标注的视频另存为文件（MJPEG AVI） |
| `--no-display` | 不弹窗，纯处理模式 |
| `--template <路径>` | 自定义数字 3 模板（默认 `assets/template3.png`） |

示例：

```bash
./build/auto_aim ~/rm2027_auto_aim_data/red3_near_flipV.avi
./build/auto_aim ~/rm2027_auto_aim_data/blue3_near_flipV.avi --save blue_result.avi
```

窗口里按 `q` / `Esc` 退出。

## 界面标注说明

- **绿色空心四边形**：装甲板识别框，四个角点为左右灯条的外侧四角
  （TL=左灯条左上、TR=右灯条右上、BR=右灯条右下、BL=左灯条左下）。
- **`red` / `blue`**：灯条颜色判定结果。
- **左上角文字**：PnP 解算结果（`tvec` 相机坐标系位置、yaw/pitch/roll 欧拉角、
  旋转向量 `rvec`、重投影误差）。
- **红色空心圆**：预测 0.1 s 后的装甲板中心位置。
- **黄色小点**：当前帧装甲板中心。

## 算法流程

1. **灯条候选**：HSV 下提取白色高亮核心（V≥235、S≤80）与高亮竖直结构
   （V≥225 + 1×15 竖直开运算），按高度/宽度/长宽比筛选，去掉短小噪点。
2. **颜色判定**：在灯条外扩 9 px 的环形区域统计红/蓝像素占比，
   占比大的一方即为灯条颜色（`red` / `blue`）。
3. **装甲板配对**：同色灯条两两配对，要求高度接近、y 中心接近、间距/高度比在
   1.2~3.2、连线倾角 ≤ 25°，再检查四边形宽高比 1.4~3.8。
4. **数字 3 校验**：将四边形透视变换到 270×112 的标准板面，取中间 60% 区域提取
   白色数字并归一化到 48×64，与模板做 IoU；IoU ≥ 0.5 认为是 3 号。
5. **帧间跟踪**：候选优先选数字 3 匹配高的，其次选靠近上一帧位置的，
   避免在多个装甲板间跳动。
6. **PnP**：物方点为 13.5 cm × 5.6 cm 的板面四角（±6.75 cm，±2.8 cm），
   相机内参 fx=fy=1739、cx=cy=320、畸变 0；用 `solvePnPGeneric(SOLVEPNP_IPPE)`
   得到平面目标的两个解，选与上一帧最连续的，规范旋转向量后计算欧拉角。
7. **预测**：对 PnP 位置做 0.5 加权平滑，差分估计速度（3D、带平滑与限幅），
   `p_pred = p + v × 0.1`，再用内参投影回像素画红色空心圆。

## 验证结果

Ubuntu 22.04.5 + OpenCV 4.5.4，`--no-display` 跑完整测试视频：

| 视频 | 总帧数 | 检测到装甲板帧数 | 其中数字 3 匹配 |
| --- | --- | --- | --- |
| red3_near_flipV.avi | 3196 | 2766 | 2677 |
| blue3_near_flipV.avi | 2128 | 2084 | 2002 |

未检测到的帧主要是装甲板背对/侧对镜头或完全出画；已检测帧中数字 3 匹配率
约 96%。

效果示例（`docs/sample_red.jpg`、`docs/sample_blue.jpg`）：

![red sample](docs/sample_red.jpg)
![blue sample](docs/sample_blue.jpg)

程序运行界面（`--flip-v` 测试视频，绿色识别框 + red 标签 + PnP 数值 + 红色预测点）：

![gui screenshot](docs/screenshot_gui.jpg)
