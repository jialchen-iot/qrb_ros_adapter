// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/livox_custom_msg_ros_converter.hpp"

#include <gtest/gtest.h>

#include <type_traits>

#if defined(QRB_ROS_ADAPTER_HAS_LIVOX_ROS_DRIVER2)

#include <cstdint>
#include <cstring>
#include <vector>

using namespace qrb::adapter;

namespace
{

namespace sensor_proto = ::qrb::contract::sensor::v1;

constexpr std::uint32_t kPointStep = 20;
constexpr std::uint32_t kWidth = 3;

void AddField(sensor_proto::PointCloud2 & cloud,
    const char * name,
    std::uint32_t offset,
    sensor_proto::PointFieldType datatype)
{
  sensor_proto::PointField * field = cloud.add_fields();
  field->set_name(name);
  field->set_offset(offset);
  field->set_datatype(datatype);
  field->set_count(1);
}

/** @brief The QCNode livox_custom layout: offset_time, x, y, z, reflectivity, tag, line. */
LivoxCustomMsgContract MakeContract()
{
  LivoxCustomMsgContract contract;
  sensor_proto::PointCloud2 & cloud = *contract.mutable_cloud();
  cloud.mutable_header()->set_frame_id("livox_frame");
  cloud.mutable_header()->mutable_stamp()->set_sec(12);
  cloud.mutable_header()->mutable_stamp()->set_nanosec(345);
  cloud.set_height(1);
  cloud.set_width(kWidth);
  cloud.set_point_step(kPointStep);
  cloud.set_row_step(kPointStep * kWidth);
  cloud.set_is_dense(true);
  AddField(cloud, "offset_time", 0, sensor_proto::POINT_FIELD_TYPE_UINT32);
  AddField(cloud, "x", 4, sensor_proto::POINT_FIELD_TYPE_FLOAT32);
  AddField(cloud, "y", 8, sensor_proto::POINT_FIELD_TYPE_FLOAT32);
  AddField(cloud, "z", 12, sensor_proto::POINT_FIELD_TYPE_FLOAT32);
  AddField(cloud, "reflectivity", 16, sensor_proto::POINT_FIELD_TYPE_UINT8);
  AddField(cloud, "tag", 17, sensor_proto::POINT_FIELD_TYPE_UINT8);
  AddField(cloud, "line", 18, sensor_proto::POINT_FIELD_TYPE_UINT8);
  contract.set_timebase(12000000345ULL);
  contract.set_lidar_id(0);
  return contract;
}

std::vector<std::uint8_t> MakePayload()
{
  std::vector<std::uint8_t> bytes(kPointStep * kWidth, 0);
  for (std::uint32_t i = 0; i < kWidth; ++i) {
    std::uint8_t * record = bytes.data() + i * kPointStep;
    const std::uint32_t offsetTime = 1000 * i;
    const float xyz[3] = {1.0f + i, 2.0f + i, 3.0f + i};
    std::memcpy(record, &offsetTime, sizeof(offsetTime));
    std::memcpy(record + 4, xyz, sizeof(xyz));
    record[16] = static_cast<std::uint8_t>(10 + i);
    record[17] = static_cast<std::uint8_t>(0x10 + i);
    record[18] = static_cast<std::uint8_t>(i);
  }
  return bytes;
}

}  // namespace

// Every record becomes one CustomPoint and the message metadata matches livox_ros_driver2.
TEST(LivoxCustomMsgRosConverter, CopiesEveryPointAndRejectsWhatItCannotRead)
{
  const LivoxCustomMsgContract contract = MakeContract();
  const std::vector<std::uint8_t> payload = MakePayload();

  LivoxCustomMsgRosMessage message;
  ASSERT_TRUE(LivoxCustomMsgRosConversion::ContractToRos(
      contract, message, ContractToRosBytes{payload.data(), payload.size()}));
  EXPECT_EQ(message.header.frame_id, "livox_frame");
  EXPECT_EQ(message.header.stamp.sec, 12);
  EXPECT_EQ(message.header.stamp.nanosec, 345u);
  EXPECT_EQ(message.timebase, 12000000345ULL);
  EXPECT_EQ(message.point_num, kWidth);
  EXPECT_EQ(message.lidar_id, 0u);
  ASSERT_EQ(message.points.size(), kWidth);
  for (std::uint32_t i = 0; i < kWidth; ++i) {
    const auto & point = message.points[i];
    EXPECT_EQ(point.offset_time, 1000 * i);
    EXPECT_FLOAT_EQ(point.x, 1.0f + i);
    EXPECT_FLOAT_EQ(point.y, 2.0f + i);
    EXPECT_FLOAT_EQ(point.z, 3.0f + i);
    EXPECT_EQ(point.reflectivity, 10 + i);
    EXPECT_EQ(point.tag, 0x10 + i);
    EXPECT_EQ(point.line, i);
  }

  LivoxCustomMsgContract missingField = MakeContract();
  missingField.mutable_cloud()->mutable_fields()->RemoveLast();
  LivoxCustomMsgContract wrongType = MakeContract();
  wrongType.mutable_cloud()->mutable_fields(0)->set_datatype(
      sensor_proto::POINT_FIELD_TYPE_FLOAT32);
  LivoxCustomMsgContract bigEndian = MakeContract();
  bigEndian.mutable_cloud()->set_is_bigendian(true);
  LivoxCustomMsgContract badLidarId = MakeContract();
  badLidarId.set_lidar_id(256);
  for (const LivoxCustomMsgContract * rejected :
      {&missingField, &wrongType, &bigEndian, &badLidarId}) {
    LivoxCustomMsgRosMessage out;
    EXPECT_FALSE(LivoxCustomMsgRosConversion::ContractToRos(
        *rejected, out, ContractToRosBytes{payload.data(), payload.size()}));
  }

  LivoxCustomMsgRosMessage out;
  EXPECT_FALSE(LivoxCustomMsgRosConversion::ContractToRos(
      contract, out, ContractToRosBytes{payload.data(), payload.size() - 1}));
  EXPECT_FALSE(LivoxCustomMsgRosConversion::ContractToRos(contract, out, ContractToRosBytes{}));
}

#else

// Without livox_ros_driver2 the mapping stays registered with a placeholder message.
TEST(LivoxCustomMsgRosConverter, IsDisabledWithoutLivoxRosDriver2)
{
  static_assert(std::is_same_v<qrb::adapter::LivoxCustomMsgRosMessage,
      qrb::adapter::UnavailableRosMessage>);
  SUCCEED();
}

#endif
