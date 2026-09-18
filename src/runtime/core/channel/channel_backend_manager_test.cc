// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#include "core/channel/channel_backend_manager.h"
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "core/channel/channel_framework_async_filter.h"

namespace aimrt::runtime::core::channel {

class MockChannelBackend : public ChannelBackendBase {
 public:
  std::string_view Name() const noexcept override { return "mock_backend"; }

  void Initialize(YAML::Node options_node) noexcept override {
    is_initialized_ = true;
  }
  void Start() override { is_statrted_ = true; }

  void Shutdown() override { is_shutdowned_ = false; }

  bool RegisterPublishType(const PublishTypeWrapper& publish_type_wrapper) noexcept override {
    is_registered_publish_type_ = true;
    return true;
  }

  bool Subscribe(const SubscribeWrapper& subscribe_wrapper) noexcept override {
    is_subscribed = true;
    last_dynamic_flag = subscribe_wrapper.allow_dynamic_subscribe;
    return true;
  }

  void Publish(MsgWrapper& msg_wrapper) noexcept override {
    is_published = true;
  }

  bool is_initialized_ = false;
  bool is_statrted_ = false;
  bool is_shutdowned_ = false;

  bool is_registered_publish_type_ = false;
  bool is_subscribed = false;
  bool is_published = false;
  bool last_dynamic_flag = false;
};

class ChannelBackendManagerTest : public ::testing::Test {
 protected:
  void SetUp() override {
    EXPECT_EQ(channel_backend_manager_.GetState(), ChannelBackendManager::State::kPreInit);
    channel_backend_manager_.RegisterChannelBackend(mock_backend_ptr_.get());

    channel_backend_manager_.SetPubTopicsBackendsRules({
        {"(.*)", {"mock_backend"}},
    });
    channel_backend_manager_.SetSubTopicsBackendsRules({
        {"(.*)", {"mock_backend"}},
    });

    // subscribe_filter_manager_ defaults to an empty manager; set it before Initialize
    // so that Subscribe() can call CreateFilterCollectorIfNotExist / GetFilterCollector.
    channel_backend_manager_.SetSubscribeFrameworkAsyncChannelFilterManager(
        &subscribe_filter_manager_);
    channel_backend_manager_.SetChannelRegistry(channel_registry_test_ptr_.get());
    channel_backend_manager_.Initialize();
    EXPECT_EQ(channel_backend_manager_.GetState(), ChannelBackendManager::State::kInit);
  }

  // Test Shutdown
  void TearDown() override {
    channel_backend_manager_.Shutdown();
    EXPECT_EQ(channel_backend_manager_.GetState(), ChannelBackendManager::State::kShutdown);
  }

  // Build a minimal valid SubscribeWrapper. `dynamic` controls allow_dynamic_subscribe.
  // Each topic string must be unique across calls within one test to avoid
  // duplicate-key rejection in ChannelRegistry.
  static SubscribeWrapper MakeWrapper(std::string topic, bool dynamic = false) {
    SubscribeWrapper w;
    w.info.topic_name = std::move(topic);
    w.info.msg_type = "test_msgs/TestMsg";
    w.info.pkg_path = "test_pkg";
    w.info.module_name = "test_module";
    w.callback = [](MsgWrapper&, std::function<void()>&& cb) { cb(); };
    w.allow_dynamic_subscribe = dynamic;
    return w;
  }

  std::unique_ptr<MockChannelBackend> mock_backend_ptr_ = std::make_unique<MockChannelBackend>();
  std::shared_ptr<ChannelRegistry> channel_registry_test_ptr_ = std::make_shared<ChannelRegistry>();
  FrameworkAsyncChannelFilterManager subscribe_filter_manager_;
  ChannelBackendManager channel_backend_manager_;
};

// Test RegisterChannelBackend, Start
TEST_F(ChannelBackendManagerTest, RegisterChannelBackend_Start) {
  EXPECT_EQ(mock_backend_ptr_->is_statrted_, false);
  channel_backend_manager_.Start();
  EXPECT_EQ(mock_backend_ptr_->is_statrted_, true);
}

// ---------------------------------------------------------------------------
// Subscribe guard tests - verifies the allow_dynamic_subscribe fix
// ---------------------------------------------------------------------------

// kInit: normal startup subscribe always succeeds (flag has no effect).
TEST_F(ChannelBackendManagerTest, Subscribe_InKInit_Succeeds) {
  EXPECT_TRUE(channel_backend_manager_.Subscribe(MakeWrapper("topic_init")));
  EXPECT_TRUE(mock_backend_ptr_->is_subscribed);
}

// kStart + flag=false: ordinary callers are still blocked after Start.
// This verifies the framework protection is preserved for all non-dynamic paths.
TEST_F(ChannelBackendManagerTest, Subscribe_InKStart_WithoutFlag_Rejected) {
  channel_backend_manager_.Start();
  EXPECT_FALSE(channel_backend_manager_.Subscribe(MakeWrapper("topic_kstart_noFlag", /*dynamic=*/false)));
  // Backend Subscribe must NOT have been called.
  EXPECT_FALSE(mock_backend_ptr_->is_subscribed);
}

// kStart + flag=true: dynamic subscribe succeeds.
// This is the core assertion of the fix: AddDynamicRecordAction sets
// allow_dynamic_subscribe=true so SubscribeRecordAction succeeds at runtime.
TEST_F(ChannelBackendManagerTest, Subscribe_InKStart_WithFlag_Succeeds) {
  channel_backend_manager_.Start();
  EXPECT_TRUE(channel_backend_manager_.Subscribe(MakeWrapper("topic_kstart_flag", /*dynamic=*/true)));
  EXPECT_TRUE(mock_backend_ptr_->is_subscribed);
  // Flag is forwarded to the backend unchanged.
  EXPECT_TRUE(mock_backend_ptr_->last_dynamic_flag);
}

// kInit subscribe followed by kStart subscribe (dynamic): both succeed.
// Simulates the full lifecycle: static action subscribed at Init, dynamic at Start.
TEST_F(ChannelBackendManagerTest, Subscribe_StaticAtInit_ThenDynamicAtStart) {
  EXPECT_TRUE(channel_backend_manager_.Subscribe(MakeWrapper("topic_static")));
  EXPECT_TRUE(mock_backend_ptr_->is_subscribed);

  channel_backend_manager_.Start();
  mock_backend_ptr_->is_subscribed = false;  // reset to distinguish the second call

  EXPECT_TRUE(channel_backend_manager_.Subscribe(MakeWrapper("topic_dynamic", /*dynamic=*/true)));
  EXPECT_TRUE(mock_backend_ptr_->is_subscribed);
}

}  // namespace aimrt::runtime::core::channel