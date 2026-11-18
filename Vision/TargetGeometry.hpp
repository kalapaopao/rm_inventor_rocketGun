#pragma once

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include "DetectionTypes.hpp"

namespace vision {

// Initial conservative thresholds; tune with real camera footage, not FPS alone.
//
// 2026-11-18 依据实拍录像（recordings/camera_20261118_152701_721.avi，539 帧）调参：
//   真实 LED：area 1069~4816，掩膜内 V>=200 占比 0.86~1.00，fill 0.34~0.94，axis 0.61~1.00
//   其它候选：area 8~474，掩膜内 V>=200 占比中位数 0.10，mean V 中位数 145
//   旧参数（circularity>=0.65）在 114 个含目标的帧里漏检 11 帧——轮廓锯齿把真目标的
//   圆度压到 0.50~0.65，被自己拒掉了；同期非目标候选 51 个全部被拒（0 误检）。
//   新判据（area>=100 & satFrac>=0.6 & axis>=0.5）漏检 0、误检 0（贴边的目标按设计剔除）。
//   注：录像里烧入的绿色 HUD 文字会形成上千个小绿块，但叠加层不进入检测输入，分析时应排除。
// 注意：饱和占比依赖曝光，改曝光后需重新验证该阈值。
struct GreenLightConfig {
    int hueMin = 35, hueMax = 85, saturationMin = 60, valueMin = 160;
    double minArea = 100.0, maxArea = 20000.0;
    double minCircularity = 0.35;  // 轮廓锯齿会压低圆度，只作弱约束
    double minAxisRatio = 0.5;     // 细长碎片（真目标被拆开的边角）在此被拒
    double minFillRatio = 0.3;     // area / (pi r^2)，比周长圆度更稳（真目标实测最低 0.34）
    // LED 核心应接近饱和：掩膜内 V >= satValue 的像素占比下限。
    double minSaturatedFraction = 0.6;
    int satValue = 200;
    int openKernelSize = 3;        // 形态学开运算核，<=1 表示不做
};

// Full-frame traditional detector: green luminous mask -> external contours ->
// area/shape/brightness gates -> fitted light centres. No trained model.
inline std::vector<Detection> detectGreenLights(const cv::Mat& image,
                                               const GreenLightConfig& config) {
    std::vector<Detection> lights;
    if (image.type() != CV_8UC3) return lights;
    cv::Mat hsv, mask;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(config.hueMin, config.saturationMin, config.valueMin),
                cv::Scalar(config.hueMax, 255, 255), mask);
    if (config.openKernelSize >= 3) {
        const cv::Mat kernel = cv::getStructuringElement(
            cv::MORPH_ELLIPSE, cv::Size(config.openKernelSize, config.openKernelSize));
        cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    }
    cv::Mat value;
    cv::extractChannel(hsv, value, 2);  // HSV 的 V 通道
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& contour : contours) {
        const double area = cv::contourArea(contour);
        const double perimeter = cv::arcLength(contour, true);
        if (area < config.minArea || area > config.maxArea || perimeter <= 0 || contour.size() < 5) continue;
        const auto bounds = cv::boundingRect(contour);
        if (bounds.x <= 0 || bounds.y <= 0 || bounds.br().x >= image.cols ||
            bounds.br().y >= image.rows) continue;
        const double circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        if (circularity < config.minCircularity) continue;
        const auto ellipse = cv::fitEllipse(contour);
        const double major = std::max(ellipse.size.width, ellipse.size.height);
        const double minor = std::min(ellipse.size.width, ellipse.size.height);
        if (major <= 0 || minor/major < config.minAxisRatio) continue;
        // 填充率：实心圆接近 1，细长/镂空碎片明显偏低。
        const cv::Point2f center = ellipse.center;
        const float radius = static_cast<float>((major + minor) * 0.25F);
        if (radius > 0) {
            const double fill = area / (CV_PI * radius * radius);
            if (fill < config.minFillRatio) continue;
        }
        // 亮度核：只有接近饱和的实心 LED 才通过，绿色塑料/反光只有零星亮点。
        {
            cv::Mat roiMask = cv::Mat::zeros(bounds.size(), CV_8U);
            const std::vector<std::vector<cv::Point>> single{contour};
            cv::drawContours(roiMask, single, 0, 255, cv::FILLED, 8, cv::noArray(), INT_MAX,
                             -bounds.tl());
            const int inside = cv::countNonZero(roiMask);
            if (inside <= 0) continue;
            cv::Mat bright;
            cv::compare(value(bounds), config.satValue, bright, cv::CMP_GE);
            cv::bitwise_and(bright, roiMask, bright);
            if (cv::countNonZero(bright) / static_cast<double>(inside) <
                config.minSaturatedFraction) continue;
        }
        Detection light;
        light.x1 = bounds.x; light.y1 = bounds.y;
        light.x2 = bounds.br().x; light.y2 = bounds.br().y;
        light.score = static_cast<float>(area); // contour area, NOT model confidence
        light.lightX = center.x; light.lightY = center.y;
        light.lightRadius = radius;
        light.lightRefined = true; light.refinePassed = true;
        lights.push_back(light);
    }
    // First acquisition prefers the largest qualifying light. Tracking associates
    // subsequent frames by position, so contour enumeration order is irrelevant.
    std::sort(lights.begin(), lights.end(), [](const Detection& a, const Detection& b) {
        return a.score > b.score;
    });
    return lights;
}

class CameraGeometry {
public:
    bool load(const std::string& path) {
        valid_ = false;
        try {
            cv::FileStorage file(path, cv::FileStorage::READ);
            if (!file.isOpened()) return false;
            file["image_width"] >> size_.width;
            file["image_height"] >> size_.height;
            file["camera_matrix"] >> matrix_;
            file["distortion_coefficients"] >> distortion_;
            if (size_.width <= 0 || size_.height <= 0 || matrix_.rows != 3 ||
                matrix_.cols != 3 || matrix_.channels() != 1 || distortion_.empty() ||
                (distortion_.rows != 1 && distortion_.cols != 1) ||
                distortion_.channels() != 1 ||
                (distortion_.total() != 4 && distortion_.total() != 5 &&
                 distortion_.total() != 8 && distortion_.total() != 12 &&
                 distortion_.total() != 14)) return false;
            matrix_.convertTo(matrix_, CV_64F);
            distortion_.convertTo(distortion_, CV_64F);
            if (!cv::checkRange(matrix_) || !cv::checkRange(distortion_) ||
                matrix_.at<double>(0, 0) <= 0 || matrix_.at<double>(1, 1) <= 0 ||
                std::abs(matrix_.at<double>(2, 2) - 1.0) > 1e-6) return false;
            valid_ = true;
            std::cout << "[Calibration] loaded " << path << " size=" << size_ << '\n';
            return true;
        } catch (const cv::Exception& e) {
            std::cerr << "[Calibration] " << e.what() << '\n';
            return false;
        }
    }

    // Keep detector/tracker/serial in raw pixels. Only convert final points to
    // optical-frame sight angles: right/down positive, radians, not 3D position.
    bool angles(cv::Point2f pixel, cv::Size frameSize, cv::Point2d& angle) const {
        if (!valid_ || frameSize != size_ || !std::isfinite(pixel.x) ||
            !std::isfinite(pixel.y) || pixel.x < 0 || pixel.y < 0 ||
            pixel.x >= size_.width || pixel.y >= size_.height) return false;
        std::vector<cv::Point2f> input{pixel}, normalized;
        cv::undistortPoints(input, normalized, matrix_, distortion_);
        angle = {std::atan(normalized[0].x), std::atan(normalized[0].y)};
        return std::isfinite(angle.x) && std::isfinite(angle.y);
    }
    cv::Size imageSize() const { return size_; }
private:
    bool valid_ = false;
    cv::Size size_;
    cv::Mat matrix_, distortion_;
};
}  // namespace vision
