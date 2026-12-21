#include "../hardware/gimbal/GimbalFrameParser.hpp"

#include <cassert>
#include <vector>

using Bytes = std::vector<uint8_t>;

Bytes packet(uint8_t mode, bool v2 = false)
{
  Bytes bytes(v2 ? 35 : 29, 0);
  bytes[0] = 0x5a;
  bytes[1] = v2 ? 0x54 : 0x53;
  bytes[2] = mode;
  bytes[25] = 0x34;
  bytes[26] = 0x12;
  if (v2 && mode != 0)
    for (int i = 27; i < 33; ++i) bytes[i] = i - 26;
  const auto n = bytes.size() - 2;
  const auto crc = tools::get_crc16(bytes.data(), n);
  bytes[n] = crc & 0xff;
  bytes[n + 1] = crc >> 8;
  return bytes;
}

int main()
{
  io::GimbalFrameParser parser;
  io::GimbalToVisionV2 frame;
  io::ClockReply reply;
  int replies = 0;
  Bytes modes;
  auto feed = [&](const Bytes & bytes) {
    std::size_t end = 0;
    for (std::size_t i = 0; i < bytes.size(); ++i)
    {
      if (i == end)
      {
        assert(parser.remaining() > 0 && parser.remaining() <= sizeof(frame));
        end += parser.remaining();
      }
      const auto kind = parser.push(bytes[i], frame, reply);
      if (kind == io::FrameKind::None) continue;
      assert(i + 1 == end);  // serial_.read 不能等下一帧的字节。
      if (kind == io::FrameKind::Sync)
      {
        ++replies;
        continue;
      }
      assert(frame.bullet_count == 0x1234);
      modes.push_back(frame.mode);
    }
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

  const auto c = packet(3, true);
  for (std::size_t split = 1; split < c.size(); ++split)
  {
    modes.clear();
    feed(Bytes(c.begin(), c.begin() + split));
    assert(modes.empty());
    if (split == 29) assert(parser.remaining() == 6);
    feed(Bytes(c.begin() + split, c.end()));
    assert(modes == Bytes{3} && frame.head[1] == 0x54);
    assert(frame.pose_time_us == 0x04030201 && frame.pose_seq == 0x0605);
  }

  modes.clear();
  stream = a;
  stream.insert(stream.end(), c.begin(), c.end());
  stream.insert(stream.end(), b.begin(), b.end());
  feed(stream);
  assert((modes == Bytes{1, 3, 2}));
  assert(frame.head[1] == 0x53 && !frame.pose_time_us && !frame.pose_seq);
  feed(packet(0, true));
  assert(modes.back() == 0 && frame.head[1] == 0x54 && !frame.pose_time_us && !frame.pose_seq);

  modes.clear();
  for (int i = 27; i < 35; ++i)
  {
    bad = c;
    bad[i] ^= 1;
    feed(bad);
    assert(modes.empty());
  }
  for (int prefix = 2; prefix < 35; ++prefix)
  {
    modes.clear();
    stream.assign(c.begin(), c.begin() + prefix);
    stream.insert(stream.end(), a.begin(), a.end());
    feed(stream);
    assert(modes == Bytes{1});
  }
  modes.clear();
  stream = {0x5a, 0x54};
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), c.begin(), c.begin() + 4);
  feed(stream);
  assert(modes == Bytes{1} && parser.remaining() == 25);
  feed(Bytes(c.begin() + 4, c.end()));
  assert((modes == Bytes{1, 3}));

  modes.clear();
  feed({0x5a, 0x54, 0x5a, 0x54});
  feed(c);  // 两个假头后保留真 V2 的前缀。
  assert(modes == Bytes{3});
  modes.clear();
  feed(Bytes(c.begin(), c.begin() + 33));
  parser.reset();
  assert(parser.remaining() == 29);
  feed(Bytes(c.begin() + 33, c.end()));
  feed(a);
  assert(modes == Bytes{1} && !frame.pose_time_us && !frame.pose_seq);

  Bytes sync(29, 0);
  sync[0] = 0x5a;
  sync[1] = 0x55;
  sync[2] = 7;
  sync[6] = 8;
  sync[13] = 9;
  auto finish = [&] {
    const auto crc = tools::get_crc16(sync.data(), 27);
    sync[27] = crc & 0xff;
    sync[28] = crc >> 8;
  };
  finish();
  modes.clear();
  for (int i = 1; i < 29; ++i)
  {
    feed({0x5a, 0x54});  // 假长帧后紧接对时应答。
    feed(Bytes(sync.begin(), sync.begin() + i));
    assert(replies == i - 1);
    feed(Bytes(sync.begin() + i, sync.end()));
    assert(replies == i && reply.id == 7 && reply.t2_us == 8 && reply.t3_us == 0x09000000);
  }
  sync[14] = 1;
  feed(sync);  // CRC 错误
  finish();
  feed(sync);  // 保留字段非零
  feed(c);
  assert(replies == 28 && modes == Bytes{3});
}
