// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_ADAPTER_HCM_IPC_ADAPTER_FLOW_CLIENT_LIVOX_CUSTOM_MSG_HCM_CONVERTER_HPP
#define QRB_ROS_ADAPTER_HCM_IPC_ADAPTER_FLOW_CLIENT_LIVOX_CUSTOM_MSG_HCM_CONVERTER_HPP

#include "qrb/contract/vendor/livox/v1/custom_msg.pb.h"
#include "qrb_ros_adapter/hcm_ipc_adapter/flow_client/point_cloud_hcm_converter.hpp"

namespace qrb::adapter
{

/**
 * The Livox CustomMsg reuses the PointCloud descriptor: its points are a point
 * cloud with the CustomPoint fields, `timebase` is the descriptor timestamp and
 * `lidar_id` is 0, as livox_ros_driver2 sets for a single lidar.
 */
using LivoxCustomMsgHcmContract = ::qrb::contract::vendor::livox::v1::CustomMsg;

template <>
ConversionResult ConvertContractToHcm<LivoxCustomMsgHcmContract, PointCloudHcmDescriptor>(
    const LivoxCustomMsgHcmContract & source,
    const DmaBufView & payload,
    PointCloudHcmDescriptor & target);

template <>
ConversionResult ConvertHcmToContract<LivoxCustomMsgHcmContract, PointCloudHcmDescriptor>(
    const PointCloudHcmDescriptor & source,
    LivoxCustomMsgHcmContract & target);

}  // namespace qrb::adapter

#endif  // QRB_ROS_ADAPTER_HCM_IPC_ADAPTER_FLOW_CLIENT_LIVOX_CUSTOM_MSG_HCM_CONVERTER_HPP
