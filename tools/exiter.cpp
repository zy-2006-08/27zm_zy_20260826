#include "exiter.hpp"

#include <atomic>
#include <csignal>
#include <stdexcept>

namespace tools
{
  static_assert(std::atomic<bool>::is_always_lock_free);
  static std::atomic<bool> exit_{false};

  Exiter::Exiter()
  {
    static std::atomic_flag initialized = ATOMIC_FLAG_INIT;
    if (initialized.test_and_set()) throw std::runtime_error("Multiple Exiter instances!");
    auto stop = [](int) { exit_ = true; };
    if (std::signal(SIGINT, stop) == SIG_ERR || std::signal(SIGTERM, stop) == SIG_ERR)
      throw std::runtime_error("Cannot register exit handler");
  }

  bool Exiter::exit() const { return exit_; }

}  // namespace tools
