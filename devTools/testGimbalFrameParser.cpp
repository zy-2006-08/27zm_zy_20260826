#include "../hardware/gimbal/GimbalFrameParser.hpp"

#include <cassert>
#include <vector>

using Bytes = std::vector<uint8_t>;

Bytes packet(uint8_t mode)
{
  Bytes bytes(29, 0);
  bytes[0] = 0x5a;
  bytes[1] = 0x53;
  bytes[2] = mode;
  const auto crc = tools::get_crc16(bytes.data(), 27);
  bytes[27] = crc & 0xff;
  bytes[28] = crc >> 8;
  return bytes;
}

int main()
{
  io::GimbalFrameParser parser;
  io::GimbalToVision frame;
  Bytes modes;
  auto feed = [&](const Bytes & bytes) {
    for (auto byte : bytes)
      if (parser.push(byte, frame)) modes.push_back(frame.mode);
  };

  const auto a = packet(1);
  const auto b = packet(2);
  const Bytes first(a.begin(), a.begin() + 8);
  const Bytes rest(a.begin() + 8, a.end());
  feed(first);
  assert(modes.empty() && parser.remaining() == rest.size());
  feed(rest);
  assert(modes == Bytes{1});

  modes.clear();
  Bytes stream = b;
  stream.insert(stream.end(), a.begin(), a.end());
  feed(stream);
  assert((modes == Bytes{2, 1}));

  modes.clear();
  auto bad = a;
  bad[12] ^= 1;
  feed(bad);
  assert(modes.empty());
  feed({0xff, 0x5a, 0x00, 0x5a, 0x5a, 0x53, 0x01});
  feed(b);  // 假帧头后面紧跟真帧，CRC 失败时不能丢掉真帧头。
  assert(modes == Bytes{2});

  modes.clear();
  feed(Bytes(a.begin(), a.end() - 1));
  feed(b);  // 上一帧少一个字节，真帧的 5A 落在坏帧末尾。
  assert(modes == Bytes{2});

  modes.clear();
  feed(first);
  parser.reset();
  feed(rest);
  assert(modes.empty());
  feed(a);
  assert(modes == Bytes{1});
}
