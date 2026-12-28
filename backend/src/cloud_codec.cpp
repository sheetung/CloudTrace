#include "cloudtrace/protocol.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>
#include <utility>
#ifdef CLOUDTRACE_HAS_LZ4
#include <lz4.h>
#endif

namespace cloudtrace {
const char* cloud_codec() {
#ifdef CLOUDTRACE_HAS_LZ4
  return "shuffle-lz4-v1";
#else
  return "compact-v1";
#endif
}

// The original frame is the only snapshot retained by SharedAdapter. A weak
// reference lets concurrent consumers reuse a live encoding without pinning
// another copy of the map or duplicating the upstream ROS subscription.
struct CloudEncoding {
  std::mutex mutex;
  std::weak_ptr<const Frame> encoded;
  std::size_t offset = 0;
};

namespace {
constexpr unsigned max_stride = 256;

std::shared_ptr<Frame> wire(const Json::Value& metadata, const uint8_t* bytes, std::size_t size) {
  const auto header = json(metadata);
  const std::size_t offset = (12 + header.size() + 3) & ~std::size_t(3);
  if (offset > max_frame_bytes || size > max_frame_bytes - offset)
    throw std::length_error("PointCloud2 exceeds frame limit");
  auto frame = std::make_shared<Frame>();
  frame->binary = true;
  auto& data = frame->bytes;
  data.reserve(offset + size);
  data.resize(offset, '\0');
  data.replace(0, 4, "RVPC");
  data[4] = 1;
  for (unsigned i = 0; i < 4; ++i) data[8 + i] = static_cast<char>((header.size() >> (8 * i)) & 0xff);
  data.replace(12, header.size(), header);
  if (size) data.append(reinterpret_cast<const char*>(bytes), size);
  return frame;
}

// Mark every referenced word, including overlapping fields (e.g. rgb/rgba).
// Keeping whole 4/8 byte words preserves field alignment and bit patterns.
unsigned pack(Json::Value& msg, const uint8_t* input, unsigned stride, unsigned width, unsigned height,
              unsigned row, std::vector<uint8_t>& packed) {
  constexpr unsigned sizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
  std::array<bool, max_stride> used{};
  unsigned align = 4;
  auto& fields = msg["fields"];
  if (!fields.isArray() || fields.empty()) return 0;
  for (const auto& field : fields) {
    const auto type = field["datatype"].asUInt();
    const auto off = field["offset"].asUInt();
    if (!type || type > 8) return 0;
    const uint64_t length = uint64_t(sizes[type]) * field["count"].asUInt();
    if (!length || off + length > stride) return 0;
    std::fill_n(used.begin() + off, length, true);
    if (type == 8) align = 8;
  }
  std::array<unsigned, max_stride> offsets{};
  offsets.fill(max_stride);
  unsigned step = 0;
  for (unsigned off = 0; off < stride; off += align) {
    const unsigned end = std::min(off + align, stride);
    if (stride % align || std::any_of(used.begin() + off, used.begin() + end, [](bool b) { return b; })) {
      for (unsigned i = off; i < end; ++i) offsets[i] = step++;
    }
  }
  if (step == stride && row == width * stride) return step;
  packed.resize(std::size_t(width) * height * step);
  for (unsigned r = 0; r < height; ++r) {
    const auto* src = input + r * row;
    auto* dst = packed.data() + r * width * step;
    if (step == stride) {
      std::memcpy(dst, src, step * width);
      continue;
    }
    for (unsigned off = 0; off < stride; off += align) {
      if (offsets[off] == max_stride) continue;
      for (unsigned i = 0; i < width; ++i)
        std::memcpy(dst + i * step + offsets[off], src + i * stride + off, align);
    }
  }
  for (auto& field : fields) field["offset"] = offsets[field["offset"].asUInt()];
  msg["point_step"] = step;
  msg["row_step"] = width * step;
  return step;
}

FramePtr encode(const FramePtr& source) {
  const auto* src = reinterpret_cast<const uint8_t*>(source->bytes.data());
  const auto offset = source->cloud->offset;
  const auto size = source->bytes.size() - offset;
  if (!size) return source;
  const unsigned length = src[8] | (src[9] << 8) | (src[10] << 16) | (unsigned(src[11]) << 24);
  auto metadata = parse(source->bytes.substr(12, length));
  auto& msg = metadata["msg"];
  const auto width = msg["width"].asUInt();
  const auto height = msg["height"].asUInt();
  const auto stride = msg["point_step"].asUInt();
  const auto row = msg["row_step"].asUInt();
  if (!width || !height || !stride || stride > max_stride ||
      uint64_t(width) * stride > row || uint64_t(row) * height != size) return source;

  std::vector<uint8_t> packed;
  const auto step = pack(msg, src + offset, stride, width, height, row, packed);
  if (!step) return source;
  auto* payload = packed.empty() ? src + offset : packed.data();
  const unsigned count = width * height;
  unsigned bytes = count * step;
#ifdef CLOUDTRACE_HAS_LZ4
  std::vector<uint8_t> compressed;
  // Avoid work for tiny deltas. An incompressible block falls back to plain
  // RVPC, without adding an encoding flag or carrying a larger payload.
  if (bytes >= 512) {
    std::vector<uint8_t> planes(bytes);
    for (unsigned c = 0; c < step; ++c) {
      for (unsigned i = 0; i < count; ++i) planes[c * count + i] = payload[i * step + c];
    }
    compressed.resize(bytes - 48);
    const int n = LZ4_compress_default(reinterpret_cast<const char*>(planes.data()),
        reinterpret_cast<char*>(compressed.data()), bytes, compressed.size());
    if (n > 0) {
      payload = compressed.data();
      bytes = n;
      msg["codec"] = cloud_codec();
    }
  }
#endif
  if (bytes == size) return source;
  auto frame = wire(metadata, payload, bytes);
  frame->topic = source->topic;
  return frame;
}
}  // namespace

FramePtr pointcloud_frame(Json::Value metadata, const std::vector<uint8_t>& data) {
  metadata["op"] = "publish";
  metadata["version"] = 2;
  metadata["msg"]["data_encoding"] = "pointcloud-binary-v1";
  metadata["msg"].removeMember("data");
  auto frame = wire(metadata, data.data(), data.size());
  frame->cloud = std::make_shared<CloudEncoding>();
  frame->cloud->offset = frame->bytes.size() - data.size();
  return frame;
}

FramePtr encoded_cloud(const FramePtr& source) {
  if (!source->cloud) return source;  // Topic errors remain JSON.
  std::lock_guard<std::mutex> lock(source->cloud->mutex);
  if (auto cached = source->cloud->encoded.lock()) return cached;
  try {
    auto frame = encode(source);
    source->cloud->encoded = frame;
    return frame;
  } catch (const std::exception&) {
    // Encoding is optional; a valid raw frame is always decodable.
    return source;
  }
}
}  // namespace cloudtrace
