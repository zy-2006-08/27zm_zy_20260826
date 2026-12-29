#include "logger.hpp"

#include <fmt/chrono.h>
#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <string>

namespace tools
{
  static std::shared_ptr<spdlog::logger> make_logger()
  {
    auto file_name = fmt::format("logs/{:%Y-%m-%d_%H-%M-%S}.log", std::chrono::system_clock::now());
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(file_name, true);
    file_sink->set_level(spdlog::level::debug);

    auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    console_sink->set_level(spdlog::level::debug);

    // 终端或磁盘卡住时丢最旧的日志，不让采集和对时线程等待输出。
    static const auto pool = std::make_shared<spdlog::details::thread_pool>(8192, 1);
    auto log = std::make_shared<spdlog::async_logger>("", spdlog::sinks_init_list{file_sink, console_sink},
      pool, spdlog::async_overflow_policy::overrun_oldest);
    log->set_level(spdlog::level::debug);
    log->flush_on(spdlog::level::info);
    return log;
  }

  std::shared_ptr<spdlog::logger> logger()
  {
    static const auto log = make_logger();
    return log;
  }

}  // namespace tools
