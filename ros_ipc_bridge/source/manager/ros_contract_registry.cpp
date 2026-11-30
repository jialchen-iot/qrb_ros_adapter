// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "qrb_ros_adapter/ros_ipc_bridge/manager/ros_contract_registry.hpp"

#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/dma_buf_copy_ros_flow_handler.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/dma_buf_ros_flow_handler.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/inline_ros_flow_handler.hpp"
#include "qrb_ros_adapter/ros_ipc_bridge/flow_bridge/ros_qos.hpp"

#define QRB_CONTRACT_MAPPING_INCLUDE_ROS_HEADERS
#include "qrb_ros_adapter/ipc_runtime/contract_mappings.def"
#undef QRB_CONTRACT_MAPPING_INCLUDE_ROS_HEADERS

#include <exception>
#include <iterator>
#include <lib_mem_dmabuf/dmabuf.hpp>
#include <memory>
#include <type_traits>
#include <utility>

namespace qrb::adapter
{

namespace
{

using DmaBufferPtr = std::shared_ptr<lib_mem_dmabuf::DmaBuffer>;

template <typename T, typename = void>
struct HasDataFdDmaBuffer : std::false_type
{
};

template <typename T>
struct HasDataFdDmaBuffer<T, std::void_t<decltype(std::declval<const T &>().data_fd)>>
  : std::is_same<std::decay_t<decltype(std::declval<const T &>().data_fd)>, DmaBufferPtr>
{
};

template <typename T, typename = void>
struct HasDmabufDmaBuffer : std::false_type
{
};

template <typename T>
struct HasDmabufDmaBuffer<T, std::void_t<decltype(std::declval<const T &>().dmabuf)>>
  : std::is_same<std::decay_t<decltype(std::declval<const T &>().dmabuf)>, DmaBufferPtr>
{
};

template <typename T>
inline constexpr bool kHasDmaBufPayload =
    HasDataFdDmaBuffer<T>::value || HasDmabufDmaBuffer<T>::value;

/** @brief A DmaBuf conversion that copies the payload into a plain ROS message. */
template <typename ConversionT, typename = void>
struct CopiesDmaBufPayload : std::false_type
{
};

template <typename ConversionT>
struct CopiesDmaBufPayload<ConversionT, std::void_t<decltype(ConversionT::kCopiesDmaBufPayload)>>
  : std::bool_constant<ConversionT::kCopiesDmaBufPayload>
{
};

template <typename RosMessageT, typename ContractT, PayloadClass Payload>
std::shared_ptr<RosFlowBridgeBase> CreateTypedRosFlowBridge(const char * nodeName,
    std::string_view contractTypeName,
    const rclcpp::NodeOptions & options,
    FlowTerminalCallback terminalCallback)
{
  std::unique_ptr<RosFlowHandler> handler;
  if constexpr (std::is_same_v<RosMessageT, UnavailableRosMessage>) {
    // The ROS package was not found at build time; CreateFlowBridge reports it.
    return nullptr;
  } else if constexpr (Payload == PayloadClass::kInline) {
    static_assert(!kHasDmaBufPayload<RosMessageT>,
        "an Inline mapping must not have a ROS message with a DmaBuffer member");
    handler = std::make_unique<InlineRosFlowHandler<RosMessageT, ContractT>>();
  } else if constexpr (CopiesDmaBufPayload<RosConversion<RosMessageT, ContractT>>::value) {
    static_assert(Payload == PayloadClass::kDmaBuf);
    static_assert(!kHasDmaBufPayload<RosMessageT>,
        "a copying DmaBuf mapping publishes a plain ROS message");
    handler = std::make_unique<DmaBufCopyRosFlowHandler<RosMessageT, ContractT>>();
  } else {
    static_assert(Payload == PayloadClass::kDmaBuf);
    static_assert(kHasDmaBufPayload<RosMessageT>,
        "a DmaBuf mapping needs a ROS message with a DmaBuffer member (data_fd or dmabuf), "
        "or a conversion with kCopiesDmaBufPayload");
    handler = std::make_unique<DmaBufRosFlowHandler<RosMessageT, ContractT>>();
  }
  return std::make_shared<RosFlowBridgeBase>(
      nodeName, options, contractTypeName, std::move(handler), std::move(terminalCallback));
}

#define QRB_DEFINE_ROS_FACTORY(                                                                    \
    Id, TypeName, Payload, ContractT, HcmDescriptorT, RosMessageT, NodeName)                       \
  std::shared_ptr<RosFlowBridgeBase> Create##Id##RosFlowBridge(                                    \
      const rclcpp::NodeOptions & options, FlowTerminalCallback terminalCallback)                  \
  {                                                                                                \
    return CreateTypedRosFlowBridge<RosMessageT, ContractT, PayloadClass::k##Payload>(             \
        NodeName, TypeName, options, std::move(terminalCallback));                                 \
  }
#define QRB_CONTRACT_MAPPING QRB_DEFINE_ROS_FACTORY
#include "qrb_ros_adapter/ipc_runtime/contract_mappings.def"
#undef QRB_CONTRACT_MAPPING
#undef QRB_DEFINE_ROS_FACTORY

const RosContractBinding kRosBindings[] = {
#define QRB_CONTRACT_MAPPING(                                                                      \
    Id, TypeName, Payload, ContractT, HcmDescriptorT, RosMessageT, NodeName)                       \
  {FindContractDescriptor(TypeName), NodeName, &Create##Id##RosFlowBridge},
#include "qrb_ros_adapter/ipc_runtime/contract_mappings.def"
#undef QRB_CONTRACT_MAPPING
};

}  // namespace

std::size_t RosContractBindingCount()
{
  return std::size(kRosBindings);
}

const RosContractBinding * RosContractBindingAt(std::size_t index)
{
  return index < std::size(kRosBindings) ? &kRosBindings[index] : nullptr;
}

const RosContractBinding * FindRosContractBinding(std::string_view contractTypeName)
{
  for (const RosContractBinding & binding : kRosBindings) {
    if (binding.descriptor != nullptr && binding.descriptor->typeName == contractTypeName) {
      return &binding;
    }
  }
  return nullptr;
}

Status CreateFlowBridge(const RosContractBinding & binding,
    const rclcpp::NodeOptions & options,
    FlowTerminalCallback terminalCallback,
    std::shared_ptr<RosFlowBridgeBase> & outBridge,
    std::string & diagnostic)
{
  outBridge.reset();
  if (binding.descriptor == nullptr || binding.createBridge == nullptr) {
    diagnostic = "Contract has no ROS Flow implementation";
    return Status::kUnsupportedContract;
  }

  try {
    outBridge = binding.createBridge(options, std::move(terminalCallback));
    if (outBridge == nullptr) {
      diagnostic = "Contract ROS message package was not available at build time";
      return Status::kUnsupportedContract;
    }
    return Status::kOk;
  } catch (const std::exception & error) {
    diagnostic = error.what();
    return Status::kResourceError;
  }
}

}  // namespace qrb::adapter
