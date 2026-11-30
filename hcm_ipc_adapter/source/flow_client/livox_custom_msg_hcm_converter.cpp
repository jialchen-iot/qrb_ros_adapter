// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_adapter/hcm_ipc_adapter/flow_client/livox_custom_msg_hcm_converter.hpp"

namespace qrb::adapter
{

template <>
ConversionResult ConvertContractToHcm<LivoxCustomMsgHcmContract, PointCloudHcmDescriptor>(
    const LivoxCustomMsgHcmContract & source,
    const DmaBufView & payload,
    PointCloudHcmDescriptor & target)
{
  // The descriptor has no timebase or lidar id; the cloud stamp carries the time.
  return ConvertContractToHcm<PointCloudHcmContract, PointCloudHcmDescriptor>(
      source.cloud(), payload, target);
}

template <>
ConversionResult ConvertHcmToContract<LivoxCustomMsgHcmContract, PointCloudHcmDescriptor>(
    const PointCloudHcmDescriptor & source,
    LivoxCustomMsgHcmContract & target)
{
  target.Clear();
  ConversionResult converted = ConvertHcmToContract<PointCloudHcmContract, PointCloudHcmDescriptor>(
      source, *target.mutable_cloud());
  if (!converted)
    return converted;
  target.set_timebase(source.timestampNs);
  target.set_lidar_id(0);
  return ConversionResult::Success();
}

}  // namespace qrb::adapter
