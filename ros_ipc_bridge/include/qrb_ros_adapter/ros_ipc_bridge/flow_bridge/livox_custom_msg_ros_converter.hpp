// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_LIVOX_CUSTOM_MSG_ROS_CONVERTER_HPP
#define QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_LIVOX_CUSTOM_MSG_ROS_CONVERTER_HPP

#include "qrb/contract/vendor/livox/v1/custom_msg.pb.h"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_conversion.hpp"

#if defined(QRB_ROS_ADAPTER_HAS_LIVOX_ROS_DRIVER2)
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

namespace qrb::adapter
{

using LivoxCustomMsgContract = ::qrb::contract::vendor::livox::v1::CustomMsg;

#if defined(QRB_ROS_ADAPTER_HAS_LIVOX_ROS_DRIVER2)

using LivoxCustomMsgRosMessage = livox_ros_driver2::msg::CustomMsg;

/**
 * @brief HCM to ROS only: copies each payload record into a CustomPoint.
 *
 * The cloud must have the fields offset_time (UINT32), x, y, z (FLOAT32),
 * reflectivity, tag and line (UINT8), count 1, little endian. Other fields are
 * ignored. point_num is width * height.
 */
template <>
struct RosConversion<LivoxCustomMsgRosMessage, LivoxCustomMsgContract>
{
  using RosType = LivoxCustomMsgRosMessage;
  using ContractType = LivoxCustomMsgContract;

  static constexpr bool kCopiesDmaBufPayload = true;

  static ConversionResult ContractToRos(const ContractType & source,
      RosType & target,
      const ContractToRosBytes & payload);
};

using LivoxCustomMsgRosConversion = RosConversion<LivoxCustomMsgRosMessage, LivoxCustomMsgContract>;

#else

using LivoxCustomMsgRosMessage = UnavailableRosMessage;

#endif

}  // namespace qrb::adapter

#endif  // QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_LIVOX_CUSTOM_MSG_ROS_CONVERTER_HPP
