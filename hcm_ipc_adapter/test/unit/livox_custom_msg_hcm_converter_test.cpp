// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_adapter/hcm_ipc_adapter/flow_client/livox_custom_msg_hcm_converter.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

using namespace qrb::adapter;

namespace
{

namespace sensor_proto = ::qrb::contract::sensor::v1;

// 1 row x 2 points of the 20-byte QCNode livox_custom record.
constexpr std::size_t kCloudBytes = 40;

LivoxCustomMsgHcmContract MakeCustomMsg()
{
  LivoxCustomMsgHcmContract message;
  sensor_proto::PointCloud2 & cloud = *message.mutable_cloud();
  cloud.mutable_header()->mutable_stamp()->set_sec(2);
  cloud.mutable_header()->mutable_stamp()->set_nanosec(42);
  cloud.mutable_header()->set_frame_id("livox_frame");
  cloud.set_height(1);
  cloud.set_width(2);
  cloud.set_point_step(20);
  cloud.set_row_step(40);
  cloud.set_is_dense(true);
  struct
  {
    const char * name;
    std::uint32_t offset;
    sensor_proto::PointFieldType datatype;
  } const fields[] = {
      {"offset_time", 0, sensor_proto::POINT_FIELD_TYPE_UINT32},
      {"x", 4, sensor_proto::POINT_FIELD_TYPE_FLOAT32},
      {"y", 8, sensor_proto::POINT_FIELD_TYPE_FLOAT32},
      {"z", 12, sensor_proto::POINT_FIELD_TYPE_FLOAT32},
      {"reflectivity", 16, sensor_proto::POINT_FIELD_TYPE_UINT8},
      {"tag", 17, sensor_proto::POINT_FIELD_TYPE_UINT8},
      {"line", 18, sensor_proto::POINT_FIELD_TYPE_UINT8},
  };
  for (const auto & in : fields) {
    sensor_proto::PointField * field = cloud.add_fields();
    field->set_name(in.name);
    field->set_offset(in.offset);
    field->set_datatype(in.datatype);
    field->set_count(1);
  }
  message.set_timebase(2000000042ULL);
  return message;
}

}  // namespace

// The cloud goes through the PointCloud descriptor; timebase comes back from its timestamp and
// lidar_id is 0.
TEST(HcmConverters, LivoxCustomMsgUsesThePointCloudDescriptor)
{
  std::vector<std::uint8_t> source(kCloudBytes, 0x5A);
  std::vector<std::uint8_t> storage(128, 0);
  PointCloudHcmDescriptor descriptor;
  descriptor.pBuf = storage.data();
  descriptor.size = storage.size();
  descriptor.offset = 0;

  const LivoxCustomMsgHcmContract message = MakeCustomMsg();
  ASSERT_TRUE(ConvertContractToHcm(message, DmaBufView{source.data(), source.size()}, descriptor));
  EXPECT_EQ(descriptor.validSize, kCloudBytes);
  EXPECT_EQ(descriptor.numFields, 7u);
  EXPECT_EQ(descriptor.timestampNs, 2000000042ULL);
  EXPECT_EQ(storage[kCloudBytes - 1], 0x5A);

  LivoxCustomMsgHcmContract back;
  ASSERT_TRUE(ConvertHcmToContract(descriptor, back));
  EXPECT_EQ(back.SerializeAsString(), message.SerializeAsString());
  EXPECT_EQ(back.lidar_id(), 0u);

  EXPECT_FALSE(ConvertContractToHcm(
      message, DmaBufView{source.data(), kCloudBytes - 1}, descriptor));
}
