// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#include "record_playback_plugin/record_playback_plugin.h"

#include <chrono>
#include <cstdio>
#include <string>
#include <utility>

#include "aimrt_module_cpp_interface/rpc/rpc_handle.h"
#include "core/aimrt_core.h"
#include "core/channel/channel_backend_tools.h"
#include "record_playback_plugin/global.h"
#include "util/time_util.h"
#include "util/topic_meta_key.h"

namespace YAML {

template <>
struct convert<aimrt::plugins::record_playback_plugin::RecordPlaybackPlugin::Options> {
  using Options = aimrt::plugins::record_playback_plugin::RecordPlaybackPlugin::Options;

  static Node encode(const Options& rhs) {
    Node node;

    node["service_name"] = rhs.service_name;
    node["timer_executor"] = rhs.timer_executor;

    node["type_support_pkgs"] = YAML::Node();
    for (const auto& type_support_pkg : rhs.type_support_pkgs) {
      Node type_support_pkg_node;
      type_support_pkg_node["path"] = type_support_pkg.path;
      node["type_support_pkgs"].push_back(type_support_pkg_node);
    }

    node["record_actions"] = YAML::Node();
    for (const auto& record_action : rhs.record_actions) {
      Node record_action_node;
      record_action_node["name"] = record_action.name;
      record_action_node["options"] = record_action.options;
      node["record_actions"].push_back(record_action_node);
    }

    node["playback_actions"] = YAML::Node();
    for (const auto& playback_action : rhs.playback_actions) {
      Node playback_action_node;
      playback_action_node["name"] = playback_action.name;
      playback_action_node["options"] = playback_action.options;
      node["playback_actions"].push_back(playback_action_node);
    }

    return node;
  }

  static bool decode(const Node& node, Options& rhs) {
    if (!node.IsMap()) return false;

    if (node["service_name"])
      rhs.service_name = node["service_name"].as<std::string>();

    if (node["type_support_pkgs"] && node["type_support_pkgs"].IsSequence()) {
      for (const auto& type_support_pkg_node : node["type_support_pkgs"]) {
        auto type_support_pkg = Options::TypeSupportPkg{
            .path = type_support_pkg_node["path"].as<std::string>()};

        rhs.type_support_pkgs.emplace_back(std::move(type_support_pkg));
      }
    }

    if (node["timer_executor"])
      rhs.timer_executor = node["timer_executor"].as<std::string>();

    if (node["record_actions"] && node["record_actions"].IsSequence()) {
      for (const auto& record_action_node : node["record_actions"]) {
        auto record_action = Options::RecordActionOptions{
            .name = record_action_node["name"].as<std::string>(),
            .options = record_action_node["options"]};

        rhs.record_actions.emplace_back(std::move(record_action));
      }
    }

    if (node["playback_actions"] && node["playback_actions"].IsSequence()) {
      for (const auto& playback_action_node : node["playback_actions"]) {
        auto playback_action = Options::PlaybackActionOptions{
            .name = playback_action_node["name"].as<std::string>(),
            .options = playback_action_node["options"]};

        rhs.playback_actions.emplace_back(std::move(playback_action));
      }
    }
    return true;
  }
};
}  // namespace YAML

namespace aimrt::plugins::record_playback_plugin {

bool RecordPlaybackPlugin::Initialize(runtime::core::AimRTCore* core_ptr) noexcept {
  try {
    core_ptr_ = core_ptr;

    YAML::Node plugin_options_node = core_ptr_->GetPluginManager().GetPluginOptionsNode(Name());

    if (plugin_options_node && !plugin_options_node.IsNull()) {
      options_ = plugin_options_node.as<Options>();
    }

    init_flag_ = true;

    // type support
    for (auto& type_support_pkg : options_.type_support_pkgs) {
      // Check for duplicate pkg
      auto finditr = std::find_if(
          options_.type_support_pkgs.begin(), options_.type_support_pkgs.end(),
          [&type_support_pkg](const auto& op) {
            if (&type_support_pkg == &op) return false;
            return op.path == type_support_pkg.path;
          });
      AIMRT_CHECK_ERROR_THROW(finditr == options_.type_support_pkgs.end(),
                              "Duplicate pkg path {}", type_support_pkg.path);

      InitTypeSupport(type_support_pkg);
    }

    AIMRT_TRACE("Load {} pkg and {} type.",
                type_support_pkg_loader_vec_.size(), type_support_map_.size());

    // record
    for (auto& record_action_options : options_.record_actions) {
      // Check duplicate record
      auto finditr = std::find_if(
          options_.record_actions.begin(), options_.record_actions.end(),
          [&record_action_options](const auto& op) {
            if (&record_action_options == &op) return false;
            return op.name == record_action_options.name;
          });
      AIMRT_CHECK_ERROR_THROW(finditr == options_.record_actions.end(),
                              "Duplicate record action {}", record_action_options.name);

      auto action_ptr = std::make_unique<RecordAction>();

      action_ptr->RegisterGetExecutorFunc(
          [this](std::string_view executor_name) -> aimrt::executor::ExecutorRef {
            return core_ptr_->GetExecutorManager().GetExecutor(executor_name);
          });
      action_ptr->RegisterGetTypeSupportFunc(
          [this](std::string_view msg_type) -> aimrt::util::TypeSupportRef {
            auto finditr = type_support_map_.find(msg_type);
            if (finditr != type_support_map_.end())
              return finditr->second.type_support_ref;
            return {};
          });
      action_ptr->Initialize(record_action_options.options);

      record_action_map_.emplace(record_action_options.name, std::move(action_ptr));
    }

    // playback
    for (auto& playback_action_options : options_.playback_actions) {
      // Check for duplicate playback
      auto finditr = std::find_if(
          options_.playback_actions.begin(), options_.playback_actions.end(),
          [&playback_action_options](const auto& op) {
            if (&playback_action_options == &op) return false;
            return op.name == playback_action_options.name;
          });
      AIMRT_CHECK_ERROR_THROW(finditr == options_.playback_actions.end(),
                              "Duplicate playback action {}", playback_action_options.name);

      auto action_ptr = std::make_unique<PlaybackAction>();

      action_ptr->RegisterGetExecutorFunc(
          [this](std::string_view executor_name) -> aimrt::executor::ExecutorRef {
            return core_ptr_->GetExecutorManager().GetExecutor(executor_name);
          });
      action_ptr->RegisterGetTypeSupportFunc(
          [this](std::string_view msg_type) -> aimrt::util::TypeSupportRef {
            auto finditr = type_support_map_.find(msg_type);
            if (finditr != type_support_map_.end())
              return finditr->second.type_support_ref;
            return {};
          });
      action_ptr->Initialize(playback_action_options.options);

      playback_action_map_.emplace(playback_action_options.name, std::move(action_ptr));
    }

    core_ptr_->RegisterHookFunc(
        runtime::core::AimRTCore::State::kPostInitLog,
        [this] {
          SetLogger(aimrt::logger::LoggerRef(
              core_ptr_->GetLoggerManager().GetLoggerProxy().NativeHandle()));
        });

    core_ptr_->RegisterHookFunc(
        runtime::core::AimRTCore::State::kPreInitModules,
        [this] {
          RegisterRpcService();
          RegisterRecordChannel();
          RegisterPlaybackChannel();
        });

    core_ptr_->RegisterHookFunc(
        runtime::core::AimRTCore::State::kPostInitExecutor,
        [this] {
          if (record_action_map_.size() != 0) {
            timer_executor_ref_ = core_ptr_->GetExecutorManager().GetExecutor(options_.timer_executor);
            AIMRT_CHECK_ERROR_THROW(timer_executor_ref_,
                                    "Can not get executor {}!", options_.timer_executor);
            AIMRT_CHECK_ERROR_THROW(timer_executor_ref_.SupportTimerSchedule(),
                                    "Executor {} didn't support TimerSchedule!", options_.timer_executor);
          }
          for (auto& itr : record_action_map_) {
            itr.second->InitExecutor(timer_executor_ref_);
          }
          for (auto& itr : playback_action_map_) {
            itr.second->InitExecutor();
          }
        });

    core_ptr_->RegisterHookFunc(
        runtime::core::AimRTCore::State::kPostStart,
        [this] {
          for (auto& itr : record_action_map_) {
            itr.second->Start();
          }
          for (auto& itr : playback_action_map_) {
            itr.second->Start();
          }
        });

    core_ptr_->RegisterHookFunc(
        runtime::core::AimRTCore::State::kPreShutdown,
        [this] {
          for (auto& itr : playback_action_map_)
            itr.second->Shutdown();

          for (auto& itr : record_action_map_)
            itr.second->Shutdown();

          SetLogger(aimrt::logger::GetSimpleLoggerRef());
        });

    plugin_options_node = options_;
    core_ptr_->GetPluginManager().UpdatePluginOptionsNode(Name(), plugin_options_node);

    return true;
  } catch (const std::exception& e) {
    AIMRT_ERROR("Initialize failed, {}", e.what());
  }

  return false;
}

void RecordPlaybackPlugin::Shutdown() noexcept {
  try {
    if (!init_flag_) return;

    for (auto& itr : playback_action_map_)
      itr.second->Shutdown();

    for (auto& itr : record_action_map_)
      itr.second->Shutdown();

  } catch (const std::exception& e) {
    AIMRT_ERROR("Shutdown failed, {}", e.what());
  }
}

void RecordPlaybackPlugin::InitTypeSupport(Options::TypeSupportPkg& options) {
  auto loader_ptr = std::make_unique<runtime::core::util::TypeSupportPkgLoader>();
  loader_ptr->LoadTypeSupportPkg(options.path);

  options.path = loader_ptr->GetDynamicLib().GetLibFullPath();

  auto type_support_array = loader_ptr->GetTypeSupportArray();

  for (const auto* item : type_support_array) {
    aimrt::util::TypeSupportRef type_support_ref(item);
    auto type_name = type_support_ref.TypeName();

    // Check for duplicate type
    auto finditr = type_support_map_.find(type_name);
    if (finditr != type_support_map_.end()) {
      AIMRT_WARN("Duplicate msg type '{}' in {} and {}.",
                 type_name, options.path, finditr->second.options.path);
      continue;
    }

    type_support_map_.emplace(
        type_name,
        TypeSupportWrapper{
            .options = options,
            .type_support_ref = type_support_ref,
            .loader_ptr = loader_ptr.get()});
  }

  type_support_pkg_loader_vec_.emplace_back(std::move(loader_ptr));
}

void RecordPlaybackPlugin::RegisterRpcService() {
  service_ptr_ = std::make_unique<RecordPlaybackServiceImpl>();

  if (!options_.service_name.empty())
    service_ptr_->SetServiceName(options_.service_name);

  service_ptr_->SetRecordActionMap(&record_action_map_);
  service_ptr_->SetPlaybackActionMap(&playback_action_map_);
  service_ptr_->SetDynamicRecordActionMap(&dynamic_record_action_map_);
  service_ptr_->SetPlugin(this);

  auto rpc_handle_ref = aimrt::rpc::RpcHandleRef(
      core_ptr_->GetRpcManager().GetRpcHandleProxy().NativeHandle());

  bool ret = rpc_handle_ref.RegisterService(service_ptr_.get());
  AIMRT_CHECK_ERROR(ret, "Register service failed.");
}

void RecordPlaybackPlugin::RegisterRecordChannel() {
  for (auto& record_action_itr : record_action_map_) {
    // Static actions: pass a shared_ptr with no-op deleter so raw unique_ptr keeps ownership.
    // The lambda inside SubscribeRecordAction will hold a shared_ptr but NOT delete the object.
    auto* raw = record_action_itr.second.get();
    auto sptr = std::shared_ptr<RecordAction>(raw, [](RecordAction*) {});
    SubscribeRecordAction(record_action_itr.first, std::move(sptr));
  }
}

void RecordPlaybackPlugin::SubscribeRecordAction(const std::string_view& action_name,
                                                 std::shared_ptr<RecordAction> action_sptr) {
  using namespace aimrt::runtime::core::channel;
  using RecordFunc = std::function<void(uint64_t, MsgWrapper&)>;

  const auto& topic_meta_map = action_sptr->GetTopicMetaMap();

  // ChannelRegistry has no Unsubscribe, so a removed-then-re-added dynamic action (same
  // action_name) must not reuse the module_name of its previous generation, or Subscribe()
  // for a topic shared with the prior generation will fail as "already subscribed". The
  // stale previous-generation registration is harmless: its RecordAction has been Shutdown(),
  // so its callback becomes a no-op once ChannelManager drops the callback.
  const uint64_t generation = subscribe_generation_.fetch_add(1, std::memory_order_relaxed);
  const std::string module_name =
      "core." + std::string(action_name) + "#" + std::to_string(generation);

  for (const auto& topic_meta_itr : topic_meta_map) {
    const auto& topic_meta = topic_meta_itr.second;

    auto finditr = type_support_map_.find(topic_meta.msg_type);
    if (finditr == type_support_map_.end()) {
      AIMRT_WARN("SubscribeRecordAction: action={}, msg_type={} not found in type support map, skip topic {}",
                 action_name, topic_meta.msg_type, topic_meta.topic_name);
      continue;
    }

    const auto& type_support_wrapper = finditr->second;
    auto type_support_ref = type_support_wrapper.type_support_ref;

    RecordFunc record_func =
        [action_sptr, topic_id{topic_meta.id}, serialization_type{topic_meta.serialization_type}](
            uint64_t cur_timestamp, MsgWrapper& msg_wrapper) {
          auto buffer_view_ptr = aimrt::runtime::core::channel::TrySerializeMsgWithCache(
              msg_wrapper, serialization_type);
          if (!buffer_view_ptr) [[unlikely]] {
            AIMRT_WARN("Can not serialize msg type '{}' with serialization type '{}'.",
                       msg_wrapper.info.msg_type, serialization_type);
            return;
          }
          auto pub_ts = std::string(msg_wrapper.ctx_ref.GetMetaValue(AIMRT_CHANNEL_CONTEXT_KEY_PUB_TIMESTAMP));
          auto pub_seq = std::string(msg_wrapper.ctx_ref.GetMetaValue(AIMRT_CHANNEL_CONTEXT_KEY_PUB_SEQ));

          action_sptr->AddRecord(
              RecordAction::OneRecord{
                  .topic_index = topic_id,
                  .log_timestamp = cur_timestamp,
                  .pub_timestamp = pub_ts.empty() ? 0 : std::stoull(pub_ts),
                  .pub_sequence = pub_seq.empty() ? 0 : static_cast<uint32_t>(std::stoul(pub_seq)),
                  .buffer_view_ptr = buffer_view_ptr});
        };

    SubscribeWrapper sub_wrapper;
    sub_wrapper.info = TopicInfo{
        .msg_type = topic_meta.msg_type,
        .topic_name = topic_meta.topic_name,
        .pkg_path = type_support_wrapper.options.path,
        .module_name = module_name,
        .msg_type_support_ref = type_support_ref};

    sub_wrapper.require_cache_serialization_types.emplace(topic_meta.serialization_type);
    sub_wrapper.callback =
        [record_func{std::move(record_func)}](
            MsgWrapper& msg_wrapper, std::function<void()>&& release_callback) {
          auto cur_timestamp = aimrt::common::util::GetCurTimestampNs();
          record_func(cur_timestamp, msg_wrapper);
          release_callback();
        };
    sub_wrapper.allow_dynamic_subscribe = true;

    bool ret = core_ptr_->GetChannelManager().Subscribe(std::move(sub_wrapper));
    AIMRT_CHECK_ERROR_THROW(ret, "Subscribe failed for action={}, topic={}!",
                            action_name, topic_meta.topic_name);
  }
}

bool RecordPlaybackPlugin::AddDynamicRecordAction(const std::string& action_name,
                                                  const RecordAction::Options& options) {
  try {
    if (dynamic_record_action_map_.count(action_name) || record_action_map_.count(action_name)) {
      AIMRT_WARN("AddDynamicRecordAction: action '{}' already exists", action_name);
      return false;
    }

    auto action_sptr = std::make_shared<RecordAction>();

    action_sptr->RegisterGetExecutorFunc(
        [this](std::string_view executor_name) -> aimrt::executor::ExecutorRef {
          return core_ptr_->GetExecutorManager().GetExecutor(executor_name);
        });
    action_sptr->RegisterGetTypeSupportFunc(
        [this](std::string_view msg_type) -> aimrt::util::TypeSupportRef {
          auto finditr = type_support_map_.find(msg_type);
          if (finditr != type_support_map_.end())
            return finditr->second.type_support_ref;
          return {};
        });

    // Build a YAML node from options so we can reuse the existing Initialize path
    YAML::Node node;
    node["bag_path"] = options.bag_path;
    node["mode"] = (options.mode == RecordAction::Options::Mode::kSignal) ? "signal" : "imd";
    node["record_enabled"] = options.record_enabled;
    // Use plugin timer_executor when options.executor is empty
    node["executor"] = options.executor.empty() ? options_.timer_executor : options.executor;
    node["max_preparation_duration_s"] = options.max_preparation_duration_s;

    YAML::Node storage_policy;
    storage_policy["max_bag_size_m"] = options.storage_policy.max_bag_size_m;
    storage_policy["msg_write_interval"] = options.storage_policy.msg_write_interval;
    storage_policy["compression_mode"] = options.storage_policy.compression_mode;
    storage_policy["compression_level"] = options.storage_policy.compression_level;
    node["storage_policy"] = storage_policy;

    YAML::Node topic_meta_list;
    for (const auto& tm : options.topic_meta_list) {
      YAML::Node tm_node;
      tm_node["topic_name"] = tm.topic_name;
      tm_node["msg_type"] = tm.msg_type;
      tm_node["record_enabled"] = tm.record_enabled;
      tm_node["sample_freq"] = tm.sample_freq;
      tm_node["serialization_type"] = tm.serialization_type;
      tm_node["cache_last_msg"] = tm.cache_last_msg;
      topic_meta_list.push_back(tm_node);
    }
    node["topic_meta_list"] = topic_meta_list;

    YAML::Node extra_file_path;
    for (const auto& p : options.extra_file_path)
      extra_file_path.push_back(p);
    node["extra_file_path"] = extra_file_path;

    action_sptr->Initialize(node);
    action_sptr->InitExecutor(timer_executor_ref_);
    action_sptr->Start();

    SubscribeRecordAction(action_name, action_sptr);
    dynamic_record_action_map_.emplace(action_name, std::move(action_sptr));

    AIMRT_INFO("AddDynamicRecordAction: added action '{}'", action_name);
    return true;
  } catch (const std::exception& e) {
    AIMRT_ERROR("AddDynamicRecordAction: action='{}' failed: {}", action_name, e.what());
    return false;
  }
}

bool RecordPlaybackPlugin::RemoveDynamicRecordAction(const std::string& action_name) {
  auto it = dynamic_record_action_map_.find(action_name);
  if (it == dynamic_record_action_map_.end()) {
    AIMRT_WARN("RemoveDynamicRecordAction: action '{}' not found in dynamic map", action_name);
    return false;
  }

  // Shutdown first so AddRecord becomes a no-op in any in-flight subscriber callbacks
  it->second->Shutdown();

  // Remove from map; subscriber callbacks still hold a shared_ptr keeping the
  // object alive in Shutdown state until ChannelManager drops the callback.
  dynamic_record_action_map_.erase(it);

  AIMRT_INFO("RemoveDynamicRecordAction: removed action '{}'", action_name);
  return true;
}

void RecordPlaybackPlugin::RegisterPlaybackChannel() {
  using namespace aimrt::runtime::core::channel;

  std::unordered_set<aimrt::runtime::core::util::TopicMetaKey,
                     aimrt::runtime::core::util::TopicMetaKey::Hash>
      playback_topic_meta_set;

  // Handle playback action
  for (auto& playback_action_itr : playback_action_map_) {
    auto& playback_action = *(playback_action_itr.second);

    const auto& topic_meta_map = playback_action.GetTopicMetaMap();

    for (const auto& topic_meta_itr : topic_meta_map) {
      playback_topic_meta_set.emplace(aimrt::runtime::core::util::TopicMetaKey{
          .topic_name = topic_meta_itr.second.topic_name,
          .msg_type = topic_meta_itr.second.msg_type});
    }
  }

  // RegisterPublishType
  for (const auto& item : playback_topic_meta_set) {
    auto finditr = type_support_map_.find(item.msg_type);

    const auto& type_support_wrapper = finditr->second;
    auto type_support_ref = type_support_wrapper.type_support_ref;

    PublishTypeWrapper pub_type_wrapper;
    pub_type_wrapper.info = TopicInfo{
        .msg_type = item.msg_type,
        .topic_name = item.topic_name,
        .pkg_path = type_support_wrapper.options.path,
        .module_name = "core",
        .msg_type_support_ref = type_support_ref};

    bool ret = core_ptr_->GetChannelManager().RegisterPublishType(std::move(pub_type_wrapper));
    AIMRT_CHECK_ERROR_THROW(ret, "Register publish type failed!");
  }

  // RegisterPubRecordFunc
  for (auto& playback_action_itr : playback_action_map_) {
    struct TopicIndexWrapper {
      const aimrt::runtime::core::channel::PublishTypeWrapper* pub_type_wrapper_ptr;
      std::string serialization_type;
    };
    std::unordered_map<uint64_t, TopicIndexWrapper> topic_id_wrapper_map;

    auto& playback_action = *(playback_action_itr.second);
    const auto& topic_meta_map = playback_action.GetTopicMetaMap();

    for (const auto& topic_meta_itr : topic_meta_map) {
      const auto& topic_meta = topic_meta_itr.second;
      auto finditr = type_support_map_.find(topic_meta.msg_type);
      const auto& type_support_wrapper = finditr->second;

      const auto* pub_type_wrapper_ptr = core_ptr_->GetChannelManager().GetChannelRegistry()->GetPublishTypeWrapperPtr(
          topic_meta.msg_type, topic_meta.topic_name, type_support_wrapper.options.path, "core");
      AIMRT_CHECK_ERROR_THROW(pub_type_wrapper_ptr, "Get publish type failed!");

      topic_id_wrapper_map.emplace(
          topic_meta.id,
          TopicIndexWrapper{
              .pub_type_wrapper_ptr = pub_type_wrapper_ptr,
              .serialization_type = topic_meta.serialization_type});
    }

    playback_action.RegisterPubRecordFunc(
        [this, topic_id_wrapper_map{std::move(topic_id_wrapper_map)}](
            const PlaybackAction::OneRecord& record) {
          auto finditr = topic_id_wrapper_map.find(record.topic_index);
          if (finditr == topic_id_wrapper_map.end()) [[unlikely]] {
            AIMRT_WARN("Invalid topic id: {}.", record.topic_index);
            return;
          }

          const auto* pub_type_wrapper_ptr = finditr->second.pub_type_wrapper_ptr;
          const auto& serialization_type = finditr->second.serialization_type;

          aimrt::channel::Context ctx;

          MsgWrapper msg_wrapper{
              .info = pub_type_wrapper_ptr->info,
              .msg_ptr = nullptr,
              .ctx_ref = ctx};

          msg_wrapper.serialization_cache.emplace(serialization_type, record.buffer_view_ptr);

          core_ptr_->GetChannelManager().Publish(std::move(msg_wrapper));
        });
  }
}

}  // namespace aimrt::plugins::record_playback_plugin
