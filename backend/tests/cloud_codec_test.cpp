#include "cloudtrace/protocol.hpp"
#include <stdexcept>
#include <string>
using namespace cloudtrace;

void check(bool ok) {
  if (!ok) throw std::runtime_error("PointCloud2 field packing mismatch");
}

Json::Value message(const FramePtr& f) {
  unsigned size = 0;
  for (unsigned i = 0; i < 4; ++i) size |= unsigned(uint8_t(f->bytes[8 + i])) << (8 * i);
  return parse(f->bytes.substr(12, size))["msg"];
}

int main() {
  Json::Value meta;
  auto& msg = meta["msg"];
  msg["width"] = 2;
  msg["height"] = 2;
  msg["point_step"] = 24;
  msg["row_step"] = 52;
  msg["is_bigendian"] = true;
  msg["header"]["frame_id"] = "world";
  msg["header"]["seq"] = 0;
  auto& fields = msg["fields"];
  auto add = [&](const char* name, int offset, int type, int count) {
    Json::Value f;
    f["name"] = name;
    f["offset"] = offset;
    f["datatype"] = type;
    f["count"] = count;
    fields.append(f);
  };
  add("rgb", 4, 7, 1);
  add("rgba", 4, 6, 1);
  add("normal", 12, 7, 2);
  add("ring", 13, 2, 2);
  std::vector<uint8_t> bytes(104);
  for (unsigned i = 0; i < bytes.size(); ++i) bytes[i] = uint8_t(i + 155);
  std::string expected;
  for (unsigned i : {0, 24, 52, 76}) {
    expected.append(bytes.begin() + i + 4, bytes.begin() + i + 8);
    expected.append(bytes.begin() + i + 12, bytes.begin() + i + 20);
  }
  const auto original = pointcloud_frame(meta, bytes);
  const auto encoded = encoded_cloud(original);
  check(encoded == encoded_cloud(original) && original != encoded);
  const auto packed = message(encoded);
  check(packed["header"] == msg["header"] && packed["is_bigendian"].asBool());
  check(packed["point_step"].asUInt() == 12 && packed["row_step"].asUInt() == 24);
  check(packed["fields"][0]["offset"].asUInt() == 0 && packed["fields"][1]["offset"].asUInt() == 0);
  check(packed["fields"][2]["offset"].asUInt() == 4 && packed["fields"][3]["offset"].asUInt() == 5);
  check(encoded->bytes.substr(encoded->bytes.size() - expected.size()) == expected);
  check(message(original)["point_step"].asUInt() == 24);
  check(original->bytes.substr(original->bytes.size() - bytes.size()) == std::string(bytes.begin(), bytes.end()));

  msg["fields"] = Json::arrayValue;
  add("coordinate", 8, 8, 1);
  auto doubles = encoded_cloud(pointcloud_frame(meta, bytes));
  check(message(doubles)["point_step"].asUInt() == 8);
  check(message(doubles)["fields"][0]["offset"].asUInt() == 0);
  msg["width"] = 0;
  msg["row_step"] = 0;
  auto empty = pointcloud_frame(meta, {});
  check(encoded_cloud(empty) == empty);
  auto error = text_frame(meta);
  check(encoded_cloud(error) == error);

  msg["width"] = 1024;
  msg["row_step"] = 1024 * 24;
  auto large = pointcloud_frame(meta, std::vector<uint8_t>(2 * 1024 * 24, 0));
  auto result = encoded_cloud(large);
  check(message(result)["point_step"].asUInt() == 8);
  if (std::string(cloud_codec()) == "shuffle-lz4-v1") {
    check(message(result)["codec"].asString() == cloud_codec());
    check(result->bytes.size() < 1024);
  } else {
    check(!message(result).isMember("codec"));
    check(result->bytes.size() > 16384);
  }
}
