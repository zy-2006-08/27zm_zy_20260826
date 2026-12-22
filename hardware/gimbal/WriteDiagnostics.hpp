#pragma once

#include <cstddef>

namespace io
{
  // 单发送线程统计。写入返回值无法确认对端接收，也不能区分超时和其他未写完整的原因。
  struct WriteDiagnostics
  {
    std::size_t attempts = 0, host_full = 0, short_writes = 0, zero = 0, exceptions = 0;

    template <class Write>
    void record(std::size_t expected, Write write)
    {
      ++attempts;
      try
      {
        const auto bytes = write();
        if (bytes == expected) ++host_full;
        else if (bytes == 0) ++zero;
        else ++short_writes;
      }
      catch (...)
      {
        ++exceptions;
        throw;
      }
    }
  };
}
