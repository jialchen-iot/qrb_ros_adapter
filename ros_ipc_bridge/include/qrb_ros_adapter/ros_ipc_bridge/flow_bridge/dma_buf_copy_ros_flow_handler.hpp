// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_DMA_BUF_COPY_ROS_FLOW_HANDLER_HPP
#define QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_DMA_BUF_COPY_ROS_FLOW_HANDLER_HPP

#include <cstdint>
#include <lib_mem_dmabuf/dmabuf.hpp>
#include <memory>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>
#include <string>
#include <utility>

#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_conversion.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_flow_handler.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_qos.hpp"

namespace qrb::adapter
{

/**
 * @brief HCM to ROS endpoint for a DmaBuf Contract published as a plain ROS message.
 *
 * The received DMA-BUF is mapped read-only for the conversion, which copies the
 * payload into the message; no DMA-BUF reaches ROS. The RosConversion policy
 * sets kCopiesDmaBufPayload and provides only ContractToRos(source, target, bytes).
 */
template <typename RosMessageT, typename ContractT>
class DmaBufCopyRosFlowHandler final : public TypedRosFlowHandler<ContractT>
{
public:
  Status Open(rclcpp::Node & node, const FlowConfig & config, std::string & diagnostic) override
  {
    if (config.direction == Direction::kRosToHcm) {
      diagnostic += "Contract supports only the HCM to ROS direction; ";
      return Status::kUnsupportedContract;
    }
    const rclcpp::QoS qos = MakeRosQos(config);
    publisher_ = node.create_publisher<RosMessageT>(config.rosTopic, qos);
    RCLCPP_INFO(node.get_logger(), "ROS endpoint QoS: %s, %s, depth=%u",
        ToString(config.qosProfile.reliability), ToString(config.qosProfile.durability),
        config.qosProfile.depth);
    return Status::kOk;
  }

  void Close() noexcept override { publisher_.reset(); }

protected:
  Status FetchTyped(ContractT &, OutboundPayload &, std::string & diagnostic) override
  {
    diagnostic += "Contract supports only the HCM to ROS direction; ";
    return Status::kBadState;
  }

  Status PublishTyped(const ContractT & source,
      InboundPayload & payload,
      std::string & diagnostic) override
  {
    if (publisher_ == nullptr)
      return Status::kBadState;
    if (!payload.hasPayload || !payload.fd.IsValid()) {
      diagnostic += "DmaBuf contract received no payload fd; ";
      return Status::kProtocolError;
    }
    if (payload.offset > payload.capacity) {
      diagnostic += "Contract payload exceeds the received DMA-BUF range; ";
      return Status::kConversionError;
    }

    auto buffer =
        std::make_shared<lib_mem_dmabuf::DmaBuffer>(payload.fd.Release(), payload.capacity);
    payload.hasPayload = false;
    if (!buffer->map()) {
      diagnostic += "failed to map the HCM DMA-BUF; ";
      return Status::kResourceError;
    }
    if (!buffer->sync_start()) {
      buffer->unmap();
      diagnostic += "failed to synchronize the HCM DMA-BUF; ";
      return Status::kResourceError;
    }

    const ContractToRosBytes bytes{
        static_cast<const std::uint8_t *>(buffer->addr()) + payload.offset,
        static_cast<std::uint64_t>(payload.capacity - payload.offset)};
    RosMessageT message;
    ConversionResult converted =
        RosConversion<RosMessageT, ContractT>::ContractToRos(source, message, bytes);

    const bool syncEnded = buffer->sync_end();
    const bool unmapped = buffer->unmap();
    if (!converted) {
      diagnostic += converted.Diagnostic();
      return Status::kConversionError;
    }
    if (!syncEnded || !unmapped) {
      diagnostic += "failed to synchronize or unmap the HCM DMA-BUF; ";
      return Status::kResourceError;
    }
    publisher_->publish(std::move(message));
    return Status::kOk;
  }

private:
  typename rclcpp::Publisher<RosMessageT>::SharedPtr publisher_;
};

}  // namespace qrb::adapter

#endif  // QRB_ROS_ADAPTER_ROS_IPC_BRIDGE_FLOW_BRIDGE_DMA_BUF_COPY_ROS_FLOW_HANDLER_HPP
