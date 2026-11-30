// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/livox_custom_msg_ros_converter.hpp"

#if defined(QRB_ROS_ADAPTER_HAS_LIVOX_ROS_DRIVER2)

#include <array>
#include <cstring>
#include <limits>
#include <string>

#include "qrb_ros_adapter/ipc_runtime/contract_validation.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_contract_header.hpp"

namespace qrb::adapter
{

namespace
{

namespace sensor_proto = ::qrb::contract::sensor::v1;

enum FieldIndex : std::size_t
{
  kOffsetTime,
  kX,
  kY,
  kZ,
  kReflectivity,
  kTag,
  kLine,
  kFieldCount
};

struct FieldSpec
{
  const char * name;
  sensor_proto::PointFieldType datatype;
  std::uint32_t size;
};

constexpr FieldSpec kFields[kFieldCount] = {
    {"offset_time", sensor_proto::POINT_FIELD_TYPE_UINT32, 4},
    {"x", sensor_proto::POINT_FIELD_TYPE_FLOAT32, 4},
    {"y", sensor_proto::POINT_FIELD_TYPE_FLOAT32, 4},
    {"z", sensor_proto::POINT_FIELD_TYPE_FLOAT32, 4},
    {"reflectivity", sensor_proto::POINT_FIELD_TYPE_UINT8, 1},
    {"tag", sensor_proto::POINT_FIELD_TYPE_UINT8, 1},
    {"line", sensor_proto::POINT_FIELD_TYPE_UINT8, 1},
};

using FieldOffsets = std::array<std::uint32_t, kFieldCount>;

ConversionResult FindFieldOffsets(const sensor_proto::PointCloud2 & cloud, FieldOffsets & offsets)
{
  for (std::size_t index = 0; index < kFieldCount; ++index) {
    const FieldSpec & spec = kFields[index];
    bool found = false;
    for (const sensor_proto::PointField & field : cloud.fields()) {
      if (field.name() != spec.name)
        continue;
      if (field.datatype() != spec.datatype || field.count() != 1) {
        return ConversionResult::Failure(
            std::string("point field '") + spec.name + "' has the wrong datatype or count");
      }
      if (field.offset() > cloud.point_step() || spec.size > cloud.point_step() - field.offset()) {
        return ConversionResult::Failure(
            std::string("point field '") + spec.name + "' exceeds point_step");
      }
      offsets[index] = field.offset();
      found = true;
      break;
    }
    if (!found) {
      return ConversionResult::Failure(
          std::string("point cloud has no '") + spec.name + "' field for a Livox CustomPoint");
    }
  }
  return ConversionResult::Success();
}

template <typename T>
T ReadField(const std::uint8_t * record, std::uint32_t offset)
{
  T value;
  std::memcpy(&value, record + offset, sizeof(value));
  return value;
}

}  // namespace

ConversionResult LivoxCustomMsgRosConversion::ContractToRos(const ContractType & source,
    RosType & target,
    const ContractToRosBytes & payload)
{
  const sensor_proto::PointCloud2 & cloud = source.cloud();
  if (cloud.is_bigendian()) {
    return ConversionResult::Failure("Livox CustomMsg points must be little endian");
  }
  if (source.lidar_id() > std::numeric_limits<std::uint8_t>::max()) {
    return ConversionResult::Failure("Livox lidar_id exceeds 255");
  }
  if (cloud.height() != 0 &&
      cloud.row_step() > std::numeric_limits<std::uint64_t>::max() / cloud.height()) {
    return ConversionResult::Failure("row_step * height overflows");
  }

  const std::uint64_t size = static_cast<std::uint64_t>(cloud.row_step()) * cloud.height();
  ConversionResult validation = ValidatePointCloud2(cloud, size);
  if (!validation)
    return validation;
  if (static_cast<std::uint64_t>(cloud.width()) * cloud.point_step() > cloud.row_step()) {
    return ConversionResult::Failure("width * point_step exceeds row_step");
  }
  if (payload.data == nullptr || size > payload.size) {
    return ConversionResult::Failure("Contract payload exceeds the received DMA-BUF range");
  }

  const std::uint64_t pointCount = static_cast<std::uint64_t>(cloud.width()) * cloud.height();
  if (pointCount > std::numeric_limits<std::uint32_t>::max()) {
    return ConversionResult::Failure("Livox CustomMsg point_num exceeds uint32");
  }

  FieldOffsets offsets{};
  ConversionResult found = FindFieldOffsets(cloud, offsets);
  if (!found)
    return found;

  HeaderToRos(cloud.header(), target.header);
  target.timebase = source.timebase();
  target.point_num = static_cast<std::uint32_t>(pointCount);
  target.lidar_id = static_cast<std::uint8_t>(source.lidar_id());
  target.rsvd = {0, 0, 0};
  target.points.resize(static_cast<std::size_t>(pointCount));

  std::size_t index = 0;
  for (std::uint32_t row = 0; row < cloud.height(); ++row) {
    const std::uint8_t * rowBytes =
        payload.data + static_cast<std::uint64_t>(row) * cloud.row_step();
    for (std::uint32_t column = 0; column < cloud.width(); ++column) {
      const std::uint8_t * record =
          rowBytes + static_cast<std::uint64_t>(column) * cloud.point_step();
      livox_ros_driver2::msg::CustomPoint & point = target.points[index++];
      point.offset_time = ReadField<std::uint32_t>(record, offsets[kOffsetTime]);
      point.x = ReadField<float>(record, offsets[kX]);
      point.y = ReadField<float>(record, offsets[kY]);
      point.z = ReadField<float>(record, offsets[kZ]);
      point.reflectivity = ReadField<std::uint8_t>(record, offsets[kReflectivity]);
      point.tag = ReadField<std::uint8_t>(record, offsets[kTag]);
      point.line = ReadField<std::uint8_t>(record, offsets[kLine]);
    }
  }
  return ConversionResult::Success();
}

}  // namespace qrb::adapter

#endif  // QRB_ROS_ADAPTER_HAS_LIVOX_ROS_DRIVER2
