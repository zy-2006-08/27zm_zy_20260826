#pragma once

#include <algorithm>
#include <optional>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

// 仅用于静态、有纹理的远景。单目只能拒绝明显违背纯旋转的视差；
// 窄视场下的整体平移、占满画面的运动物体仍可能被当成转动。
class FlowRotation {
public:
    FlowRotation(const cv::Mat& K, const cv::Mat& D) : distortion_(D.clone()) {
        K.convertTo(K_, CV_64F);
        // 两次 2×2 均值，像素中心对应原图 4*x + 1.5。
        K_.rowRange(0, 2) *= 0.25;
        K_.at<double>(0, 2) -= 0.375;
        K_.at<double>(1, 2) -= 0.375;
    }

    const char* reason() const { return reason_; }
    int feature_count() const { return featureCount_; }
    int feature_cells() const { return featureCells_; }

    // 相机自身在上一帧相机坐标系中的旋转向量，单位 rad。失败也推进基准。
    std::optional<cv::Vec3d> update(const cv::Mat& bgr) {
        featureCount_ = featureCells_ = 0;
        std::swap(prev_, last_);
        std::swap(prevRaw_, raw_);
        std::swap(prevPyramid_, lastPyramid_);
        const bool prevBuilt = lastBuilt_;
        lastBuilt_ = false;
        if (bgr.size() != cv::Size(1440, 1080) || bgr.type() != CV_8UC3) {
            last_.release();
            return fail("invalid");
        }
        cv::resize(bgr, small_, {720, 540}, 0, 0, cv::INTER_AREA);
        cv::cvtColor(small_, half_, cv::COLOR_BGR2GRAY);
        // 清晰度不是位移，保留原尺度及原门限，避免降采样掩盖模糊。
        cv::Laplacian(half_, lap_, CV_16S);
        const double sharpness = cv::norm(lap_, cv::NORM_L1);
        if (sharpness < 4 * lap_.total()) {
            last_.release();
            return fail("blurry");
        }
        // 白噪声也有很强的拉普拉斯响应，但跨四像素差分与它的比约为 sqrt(2/20)。
        const double contrast = cv::norm(half_(cv::Rect(0, 0, 716, 536)),
                                         half_(cv::Rect(4, 4, 716, 536)), cv::NORM_L1);
        if (contrast < 0.40 * sharpness) {
            last_.release();
            return fail("noise");
        }
        cv::resize(half_, raw_, {360, 270}, 0, 0, cv::INTER_AREA);
        // 抑制高频纹理导致的 LK 亚像素插值偏差。
        cv::GaussianBlur(raw_, last_, {3, 3}, 0.9);
        if (prev_.empty()) return fail("no_prev");

        std::vector<cv::Point2f> a, b, back;
        // 平滑前全图找点，再按 12×6 小格保留最强响应，不漏掉小窗之间的纹理。
        // 高对比度时先用较高阈值，避免构造上万个候选点；弱纹理格再完整补搜。
        cv::FAST(prevRaw_, corners_, 40);
        cv::KeyPoint best[72];
        for (const auto& c : corners_) {
            auto& slot = best[int(c.pt.y) / 45 * 12 + int(c.pt.x) / 30];
            if (c.response > slot.response) slot = c;
        }
        int selected[12] = {};
        for (int i = 0; i < 72; ++i) {
            auto& c = best[i];
            if (c.response == 0) {
                const int x = i % 12 * 30, y = i / 12 * 45;
                const auto roi = cv::Rect(x - 3, y - 3, 36, 51) & cv::Rect(0, 0, 360, 270);
                cv::FAST(prevRaw_(roi), corners_, 7);
                if (corners_.empty()) continue;
                c = *std::max_element(corners_.begin(), corners_.end(),
                    [](const auto& l, const auto& r) { return l.response < r.response; });
                c.pt += cv::Point2f(roi.tl());
            }
            a.push_back(c.pt);
            ++selected[int(c.pt.y) / 90 * 4 + int(c.pt.x) / 90];
        }
        featureCount_ = int(a.size());
        for (int n : selected) featureCells_ += n >= 3;
        if (a.size() < 30) return fail("sparse");
        if (featureCells_ < 8) return fail("coverage");
        std::vector<uchar> ok, reverse;
        std::vector<float> err;
        // 正反向共用带梯度的金字塔，下一对继续用当前帧。
        const cv::Size win(15, 15);
        constexpr int levels = 1;
        if (!prevBuilt) cv::buildOpticalFlowPyramid(prev_, prevPyramid_, win, levels);
        cv::buildOpticalFlowPyramid(last_, lastPyramid_, win, levels);
        lastBuilt_ = true;
        cv::calcOpticalFlowPyrLK(prevPyramid_, lastPyramid_, a, b, ok, err, win, levels);
        cv::calcOpticalFlowPyrLK(lastPyramid_, prevPyramid_, b, back, reverse, cv::noArray(), win, levels);
        std::vector<cv::Point2f> p, q;
        for (size_t i = 0; i < a.size(); ++i) {
            if (ok[i] && reverse[i] && err[i] < 20 && cv::norm(back[i] - a[i]) < 0.3 &&
                b[i].inside(cv::Rect2f(0, 0, 360, 270))) {
                p.push_back(a[i]);
                q.push_back(b[i]);
            }
        }
        if (p.size() < 30 || p.size() < 0.7 * a.size()) return fail("tracking");

        std::vector<cv::Point2f> x, y;
        cv::undistortPoints(p, x, K_, distortion_);
        cv::undistortPoints(q, y, K_, distortion_);
        // 新帧视线转回旧帧视线，得到相机转动（与画面运动方向相反）。
        cv::Matx33d R;
        const double focal = std::max(K_.at<double>(0, 0), K_.at<double>(1, 1));
        for (int pass = 0; pass < 2; ++pass) {
            cv::Matx33d H = cv::Matx33d::zeros();
            int cells[12] = {}, count = 0;
            for (size_t i = 0; i < p.size(); ++i) {
                const auto u = cv::normalize(cv::Vec3d(x[i].x, x[i].y, 1));
                const auto v = cv::normalize(cv::Vec3d(y[i].x, y[i].y, 1));
                // 0.25 像素仍对应原图 1 像素。
                if (pass && cv::norm(u - R * v) * focal > 0.25) continue;
                H += u * v.t();
                ++cells[int(p[i].y / 90) * 4 + int(p[i].x / 90)];
                ++count;
            }
            int covered = 0;
            for (int n : cells) covered += n >= 3;
            if (count < 30 || count < 0.85 * p.size()) return fail("outliers");
            if (covered < 8) return fail("coverage");
            cv::Matx33d U, Vt;
            cv::Vec3d w;
            cv::SVD::compute(H, w, U, Vt);
            R = U * Vt;
            if (cv::determinant(R) < 0) return fail("reflection");
        }
        cv::Vec3d rotation;
        cv::Rodrigues(R, rotation);
        reason_ = "ok";
        return rotation;
    }

private:
    std::optional<cv::Vec3d> fail(const char* why) {
        reason_ = why;
        return std::nullopt;
    }
    const char* reason_ = "no_prev";
    int featureCount_ = 0, featureCells_ = 0;
    std::vector<cv::KeyPoint> corners_;
    cv::Mat K_, distortion_, prev_, last_, small_, half_, lap_, prevRaw_, raw_;
    std::vector<cv::Mat> prevPyramid_, lastPyramid_;
    bool lastBuilt_ = false;
};
