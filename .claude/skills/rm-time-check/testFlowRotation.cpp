#include "FlowRotation.hpp"

#include <iostream>
#include <string_view>

int main(int argc, char** argv) {
    cv::setNumThreads(argc > 2 && std::string_view(argv[2]) == "2" ? 2 : 1);
    const cv::Matx33d K(2389, 0, 706, 0, 2388, 524, 0, 0, 1);
    FlowRotation flow(cv::Mat(K), cv::Mat::zeros(1, 5, CV_64F));
    cv::Mat texture(270, 360, CV_8U), base;
    cv::RNG rng(42);
    rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
    cv::resize(texture, texture, {1440, 1080}, 0, 0, cv::INTER_CUBIC);
    cv::cvtColor(texture, base, cv::COLOR_GRAY2BGR);
    int failures = 0;
    auto check = [&](const char* name, const cv::Mat& image, std::optional<cv::Vec3d> expected) {
        const auto got = flow.update(image);
        const std::string_view reason = flow.reason();
        const bool ok = (expected ? got && cv::norm(*got - *expected) < 0.00015 : !got) &&
                        !reason.empty() && reason.find_first_of(" \n\t") == reason.npos &&
                        (reason == "ok") == got.has_value();
        std::cout << (ok ? "PASS " : "FAIL ") << name << " reason=" << reason;
#ifndef FLOW_BASELINE
        const int count = flow.feature_count(), cells = flow.feature_cells();
        std::cout << " points=" << count << " cells=" << cells;
        if ((got && (count < 30 || cells < 8)) || cells > 12 || cells * 3 > count ||
            ((reason == "no_prev" || reason == "invalid" || reason == "blurry" || reason == "noise") &&
             (count || cells))) ++failures;
#endif
        if (got) std::cout << " rad=" << *got;
        std::cout << '\n';
        failures += !ok;
    };
    check("first", base, std::nullopt);
    check("still", base, cv::Vec3d(0, 0, 0));
    for (cv::Vec3d angle : {cv::Vec3d(0.006, 0, 0), cv::Vec3d(0, -0.008, 0),
                            cv::Vec3d(0, 0, 0.014), cv::Vec3d(-0.004, 0.005, -0.006)}) {
        cv::Matx33d R;
        cv::Rodrigues(angle, R);
        cv::Mat rotated;
        cv::warpPerspective(base, rotated, K * R.t() * K.inv(), base.size());
        check("rotate", rotated, angle);
        check("return", base, -angle);
    }
    cv::Mat split = base.clone();
    base.colRange(720, 1432).copyTo(split.colRange(728, 1440));
    check("two depths", split, std::nullopt);
    check("new baseline", split, cv::Vec3d(0, 0, 0));
    cv::Mat blur;
    cv::GaussianBlur(base, blur, {41, 41}, 9);
    check("blur", blur, std::nullopt);
    check("blur again", blur, std::nullopt);
    check("after blur", base, std::nullopt);
    cv::Mat unrelated;
    cv::flip(base, unrelated, 1);
    check("unrelated", unrelated, std::nullopt);
    cv::Mat patch = cv::Mat::zeros(base.size(), base.type());
    cv::Rect roi(0, 0, 630, 600);
    base(roi).copyTo(patch(roi));
    check("localized", patch, std::nullopt);
    check("localized again", patch, std::nullopt);
    check("blank", cv::Mat::zeros(base.size(), base.type()), std::nullopt);
    // 120 Hz，曝光期间按匀速绕 Y 轴转动，积分 9 个时刻的原图。
    constexpr double speed = 0.35, exposure = 0.0035, step = speed / 120;
    std::vector<cv::Mat> frames;
    for (int i = 0; i < 12; ++i) {
        cv::Mat sum = cv::Mat::zeros(base.size(), CV_32F);
        for (int j = -4; j <= 4; ++j) {
            cv::Matx33d R;
            cv::Rodrigues(cv::Vec3d(0, step * i + speed * exposure * j / 9, 0), R);
            cv::Mat image;
            cv::warpPerspective(texture, image, K * R.t() * K.inv(), base.size());
            cv::accumulate(image, sum);
        }
        cv::Mat gray, bgr;
        sum.convertTo(gray, CV_8U, 1.0 / 9);
        cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
        frames.push_back(bgr);
    }
    check("exposure first", frames.front(), std::nullopt);
    for (int i = 1; i < 12; ++i) check("exposure", frames[i], cv::Vec3d(0, step, 0));
    auto benchmark = [&](const char* name, double increment) {
        // 来回播放，排除生成图像和日志开销。
        const int end = int(frames.size()) - 1;
        int accepted = 0;
        const auto start = cv::getTickCount();
        double maxError = 0, sum = 0;
        for (int i = 1; i <= 660; ++i) {
            const auto angle = flow.update(frames[std::abs(i % (2 * end) - end)]);
            if (!angle) continue;
            ++accepted;
            const double expected = (i - 1) % (2 * end) < end ? -increment : increment;
            maxError = std::max(maxError, cv::norm(*angle - cv::Vec3d(0, expected, 0)));
            sum += (*angle)[1] / expected;
        }
        const double ms = (cv::getTickCount() - start) * 1000 / cv::getTickFrequency() / 660;
        std::cout << name << " accepted=" << accepted << "/660 ms/pair=" << ms << " fps=" << 1000 / ms << '\n';
        std::cout << "threads=" << cv::getNumThreads() << " max_error_rad=" << maxError
                  << " mean_y_ratio=" << (accepted ? sum / accepted : 0) << '\n';
        failures += accepted != 660 || maxError >= 0.00015;
    };
    if (argc > 1) benchmark("exposure", step);
    frames.clear();
    // 低对比度书架：不同高度的书脊、标签和层板，不使用随机纹理。
    cv::Mat room(base.size(), CV_8U, cv::Scalar(119));
    for (int y = 0; y < room.rows; y += 136) {
        cv::rectangle(room, {0, y + 126, room.cols, 8}, 142, cv::FILLED);
        for (int x = 0; x < room.cols; ) {
            const int w = 14 + (x * 7 + y) % 21, h = 80 + (x + y * 3) % 45;
            cv::rectangle(room, {x, y + 126 - h, w - 3, h}, 132 + x % 12, cv::FILLED);
            cv::rectangle(room, {x + 2, y + 64, w - 7, 20}, 113, cv::FILLED);
            for (int j = 0; j < 3; ++j)
                cv::rectangle(room, {x + 3, y + 67 + j * 5, w - 9, 2}, 135, cv::FILLED);
            x += w;
        }
    }
    const double indoorStep = 9.46 * CV_PI / 180 / 120;
    check("reset", {}, std::nullopt);
    for (int i = 0; i <= 8; ++i) {
        cv::Matx33d R;
        cv::Rodrigues(cv::Vec3d(0, indoorStep * i, 0), R);
        cv::Mat gray, image;
        cv::warpPerspective(room, gray, K * R.t() * K.inv(), room.size(), cv::INTER_LINEAR,
                            cv::BORDER_REPLICATE);
        cv::cvtColor(gray, image, cv::COLOR_GRAY2BGR);
        frames.push_back(image);
        if (i == 0) check("room first", image, std::nullopt);
        else check("room", image, cv::Vec3d(0, indoorStep, 0));
    }
    if (argc > 1) benchmark("room", indoorStep);
    cv::Mat flat(base.size(), base.type(), cv::Scalar::all(120));
    check("flat", flat, std::nullopt);
    check("flat repeated", flat, std::nullopt);
    for (int i = 0; i < 3; ++i) {
        cv::Mat noise(room.size(), CV_8U), image;
        rng.fill(noise, cv::RNG::NORMAL, 120, i == 0 ? 8 : 45);
        cv::cvtColor(noise, image, cv::COLOR_GRAY2BGR);
        check("noise", image, std::nullopt);
        check("frozen noise", image, std::nullopt);
    }
    return failures ? 1 : 0;
}
