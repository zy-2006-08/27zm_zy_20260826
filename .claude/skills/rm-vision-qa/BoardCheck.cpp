#include "hardware/camera.hpp"
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <thread>

namespace
{
  struct Calibration
  {
    cv::Matx33d K;
    cv::Vec<double, 5> distortion;
    cv::Matx33d R;
    cv::Vec3d t;
  };

  std::vector<cv::Point3d> grid(cv::Size size, double square_mm)
  {
    // 原点放在内角点阵列中心，PnP 的平移就是板中心（米）。
    std::vector<cv::Point3d> points;
    const double step = square_mm / 1000;
    for (int y = 0; y < size.height; ++y)
      for (int x = 0; x < size.width; ++x)
        points.emplace_back((x - (size.width - 1) * 0.5) * step, (y - (size.height - 1) * 0.5) * step, 0);
    return points;
  }

  bool measure(const Calibration & c, const std::vector<cv::Point3d> & board,
               const std::vector<cv::Point2f> & corners, cv::Vec3d & center, double & rms)
  {
    if (corners.size() != board.size() || !cv::checkRange(corners)) return false;
    cv::Vec3d rotation, position;
    if (!cv::solvePnP(board, corners, c.K, c.distortion, rotation, position) ||
        !cv::checkRange(rotation) || !cv::checkRange(position) || position[2] <= 0) return false;

    cv::Matx33d R;
    cv::Rodrigues(rotation, R);
    std::vector<cv::Point2d> projected;
    cv::projectPoints(board, rotation, position, c.K, c.distortion, projected);
    double sum = 0;
    for (size_t i = 0; i < board.size(); ++i) {
      if (!(R(2, 0) * board[i].x + R(2, 1) * board[i].y + position[2] > 0)) return false;
      const auto error = projected[i] - cv::Point2d(corners[i]);
      sum += error.dot(error);
    }
    rms = std::sqrt(sum / board.size());
    center = c.R * position + c.t;
    return cv::checkRange(center) && std::isfinite(rms);
  }

  bool self_test()
  {
    const Calibration c{{1100, 0, 640, 0, 1080, 480, 0, 0, 1}, {-0.1, 0.02, 0.001, 0, 0},
                        {0, 0, 1, -1, 0, 0, 0, -1, 0}, {0.15, -0.04, 0.05}};
    const auto board = grid({9, 6}, 25);
    if (cv::norm(board.front() - cv::Point3d(-0.1, -0.0625, 0)) > 1e-12) return false;
    std::vector<cv::Point2d> pixels;
    cv::projectPoints(board, cv::Vec3d(0.2, -0.3, 0.1), cv::Vec3d(0.12, -0.08, 1.5), c.K, c.distortion, pixels);
    std::vector<cv::Point2f> corners(pixels.begin(), pixels.end());
    cv::Vec3d center;
    double rms;
    return measure(c, board, corners, center, rms) && rms < 1e-4 &&
           cv::norm(center - cv::Vec3d(1.65, -0.16, 0.13)) < 1e-5;
  }
}

int main(int argc, char ** argv) try
{
  using namespace std::chrono;
  if (argc == 2 && std::string(argv[1]) == "--self-test") return self_test() ? 0 : 1;
  if (argc != 4) throw std::invalid_argument("usage: ./rm_board <inner_cols> <inner_rows> <square_mm>");
  auto dimension = [](const std::string & text) {
    size_t end;
    const int n = std::stoi(text, &end);
    if (end != text.size() || n < 3 || n > 256) throw std::invalid_argument("expected 3..256 inner corners per axis");
    return n;
  };
  const cv::Size size(dimension(argv[1]), dimension(argv[2]));
  size_t end;
  const double mm = std::stod(argv[3], &end);
  if (argv[3][end] || !std::isfinite(mm) || mm / 1000 <= 0) throw std::invalid_argument("invalid square_mm");
  const auto board = grid(size, mm);
  const std::string path = "../configs/sb_long.yaml";
  const auto yaml = YAML::LoadFile(path);
  Calibration c;
  auto load = [&](const char * key, auto & matrix) {
    const auto data = yaml[key].as<std::vector<double>>();
    if (data.size() != std::size(matrix.val) || !cv::checkRange(data)) throw std::invalid_argument(key);
    std::copy(data.begin(), data.end(), matrix.val);
  };
  load("camera_matrix", c.K);
  load("distort_coeffs", c.distortion);
  load("R_camera2gimbal", c.R);
  load("t_camera2gimbal", c.t);
  if (c.K(0, 0) <= 0 || c.K(1, 1) <= 0) throw std::invalid_argument("invalid focal length");

  std::cerr << "One location per run: keep the flat board still in front of the fixed, disconnected gimbal.\n";
  std::ofstream out("board.csv");
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out << "t_us,session,frame,x,y,z,rms_px\n" << std::setprecision(12);
  io::Camera camera(path);
  const auto deadline = steady_clock::now() + seconds(10);
  while (steady_clock::now() < deadline) {
    cv::Mat image;
    steady_clock::time_point timestamp;
    io::CameraTiming timing;
    if (!camera.try_read(image, timestamp, &timing)) {
      std::this_thread::sleep_for(milliseconds(1));
      continue;
    }
    out << duration_cast<microseconds>(timestamp.time_since_epoch()).count() << ',' << timing.session << ',' << timing.frame_id;
    std::vector<cv::Point2f> corners;
    cv::Vec3d center;
    double rms;
    bool valid = false;
    try {
      valid = !image.empty() && cv::findChessboardCornersSB(image, size, corners) && measure(c, board, corners, center, rms);
    } catch (const cv::Exception & e) {
      std::cerr << e.what() << '\n';
    }
    if (valid) out << ',' << center[0] << ',' << center[1] << ',' << center[2] << ',' << rms << '\n';
    else out << ",,,,\n";
  }
  out.close();
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
