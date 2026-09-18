// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#pragma once

#include "core/logger/logger_manager.h"
#include "record_playback_plugin/playback_action.h"
#include "record_playback_plugin/record_action.h"

#include "record_playback.aimrt_rpc.pb.h"

namespace aimrt::plugins::record_playback_plugin {

class RecordPlaybackPlugin;

class RecordPlaybackServiceImpl : public aimrt::protocols::record_playback_plugin::RecordPlaybackServiceCoService {
 public:
  RecordPlaybackServiceImpl() = default;
  ~RecordPlaybackServiceImpl() override = default;

  void SetRecordActionMap(
      std::unordered_map<std::string_view, std::unique_ptr<RecordAction>>* record_action_map_ptr) {
    record_action_map_ptr_ = record_action_map_ptr;
  }

  void SetDynamicRecordActionMap(
      std::unordered_map<std::string, std::shared_ptr<RecordAction>>* dynamic_record_action_map_ptr) {
    dynamic_record_action_map_ptr_ = dynamic_record_action_map_ptr;
  }

  void SetPlaybackActionMap(
      std::unordered_map<std::string_view, std::unique_ptr<PlaybackAction>>* playback_action_map_ptr) {
    playback_action_map_ptr_ = playback_action_map_ptr;
  }

  void SetPlugin(RecordPlaybackPlugin* plugin_ptr) {
    plugin_ptr_ = plugin_ptr;
  }

  aimrt::co::Task<aimrt::rpc::Status> StartRecord(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::StartRecordReq& req,
      ::aimrt::protocols::record_playback_plugin::StartRecordRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> StopRecord(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::StopRecordReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> StartPlayback(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::StartPlaybackReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> StopPlayback(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::StopPlaybackReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> UpdateMetadata(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::UpdateMetadataReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> UpdateRecordAction(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::UpdateRecordActionReq& req,
      ::aimrt::protocols::record_playback_plugin::UpdateRecordActionRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> GetRecordActionStatus(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::GetRecordActionStatusReq& req,
      ::aimrt::protocols::record_playback_plugin::GetRecordActionStatusRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> AddRecordAction(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::AddRecordActionReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

  aimrt::co::Task<aimrt::rpc::Status> RemoveRecordAction(
      aimrt::rpc::ContextRef ctx_ref,
      const ::aimrt::protocols::record_playback_plugin::RemoveRecordActionReq& req,
      ::aimrt::protocols::record_playback_plugin::CommonRsp& rsp) override;

 private:
  enum class ErrorCode : uint32_t {
    kSuc = 0,
    kInvalidActionName = 1,
    kInvalidActionMode = 2,
    kStartRecordFailed = 3,
    kStartPlaybackFailed = 4,
    kStopRecordFailed = 5,
    kAddActionFailed = 6,
    kRemoveActionFailed = 7,
    kPluginNotSet = 8,
  };

  static constexpr std::string_view kErrorInfoArray[] = {
      "",
      "INVALID_ACTION_NAME",
      "INVALID_ACTION_MODE",
      "START_RECORD_FAILED",
      "START_PLAYBACK_FAILED",
      "STOP_RECORD_FAILED",
      "ADD_ACTION_FAILED",
      "REMOVE_ACTION_FAILED",
      "PLUGIN_NOT_SET"};

  template <typename T>
  void SetErrorCode(ErrorCode code, T& rsp) {
    rsp.set_code(static_cast<uint32_t>(code));
    rsp.set_msg(std::string(kErrorInfoArray[static_cast<uint32_t>(code)]));
  }

  // Looks up an action by name, checking the static map first, then the dynamic map.
  RecordAction* LookupRecordAction(const std::string& action_name) {
    if (record_action_map_ptr_) {
      auto finditr = record_action_map_ptr_->find(action_name);
      if (finditr != record_action_map_ptr_->end()) return finditr->second.get();
    }
    if (dynamic_record_action_map_ptr_) {
      auto finditr = dynamic_record_action_map_ptr_->find(action_name);
      if (finditr != dynamic_record_action_map_ptr_->end()) return finditr->second.get();
    }
    return nullptr;
  }

  std::unordered_map<std::string_view, std::unique_ptr<RecordAction>>* record_action_map_ptr_ = nullptr;
  std::unordered_map<std::string, std::shared_ptr<RecordAction>>* dynamic_record_action_map_ptr_ = nullptr;
  std::unordered_map<std::string_view, std::unique_ptr<PlaybackAction>>* playback_action_map_ptr_ = nullptr;
  RecordPlaybackPlugin* plugin_ptr_ = nullptr;

  friend class RecordPlaybackServiceImplTestAccessor;
};

}  // namespace aimrt::plugins::record_playback_plugin
