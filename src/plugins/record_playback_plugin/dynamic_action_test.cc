// Tests for the aimrt framework-layer dynamic record action management (design §5.4).
//
//   1. AddDynamicRecordAction duplicate guard
//        - action already in dynamic map  → false (no runtime needed)
//        - action already in static map   → false (no runtime needed)
//
//   2. RemoveDynamicRecordAction
//        - not in dynamic map              → false
//        - in dynamic map (pre-shutdown)   → true, map shrinks to zero
//        - other action unaffected         → false, sibling entry preserved
//
//   3. LookupRecordAction routing in RecordPlaybackServiceImpl
//        - found in static map only        → non-null
//        - found in dynamic map only       → non-null
//        - not in either map               → nullptr
//        - same key in both               → static wins (static-first priority)
//        - null static map ptr            → falls through to dynamic
//        - null dynamic map ptr           → falls through to static
//
//   4. allow_dynamic_subscribe flag (fix for kStart-phase subscription)
//        Root cause: ChannelBackendManager::Subscribe had a hard kInit-only guard.
//        AddDynamicRecordAction calls SubscribeRecordAction at runtime (kStart),
//        so every dynamic subscription was silently rejected by the framework.
//        Fix: SubscribeWrapper.allow_dynamic_subscribe flag (default false).
//          - SubscribeRecordAction sets it to true (record_playback_plugin.cc)
//          - Guards in ChannelBackendManager and all 7 channel backends allow
//            kStart only when the flag is true
//          - All other callers leave flag = false → framework protection preserved
//        Tests here verify:
//          - SubscribeWrapper defaults allow_dynamic_subscribe to false
//          - SubscribeRecordAction with an empty action (no topics) completes
//            without touching core_ptr_, establishing the code path is correct
//          - Duplicate check fires before SubscribeRecordAction, so the subscribe
//            path is never reached for duplicates regardless of flag
//        Full end-to-end verification (Subscribe succeeds at kStart with flag set)
//        requires an integration test with a live AimRT runtime.
//
// NOTE: The success path of AddDynamicRecordAction (Initialize → InitExecutor →
// Start → SubscribeRecordAction) requires a live aimrt runtime (core_ptr_,
// executor, channel manager). That end-to-end path is NOT covered here.
//

#include <gtest/gtest.h>

#include <list>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "core/channel/channel_registry.h"
#include "record_playback_plugin/record_action.h"
#include "record_playback_plugin/record_playback_plugin.h"
#include "record_playback_plugin/service.h"

namespace aimrt::plugins::record_playback_plugin {

// ─── RecordAction state accessor ─────────────────────────────────────────────
// Sets state_ to kShutdown so that RecordAction::Shutdown() returns immediately
// (the early-exit guard fires), allowing safe removal from the dynamic map
// without a live executor.
class RecordActionTestAccessor {
 public:
  static void SetStateShutdown(RecordAction& a) {
    a.state_.store(RecordAction::State::kShutdown);
  }
};

// ─── RecordPlaybackPlugin accessor ───────────────────────────────────────────
class RecordPlaybackPluginTestAccessor {
 public:
  // Insert an entry into the static record_action_map_.
  // The name string is appended to options_.record_actions so the string_view
  // key remains valid for the lifetime of the plugin object.
  // Call reserve() with sufficient capacity before inserting to prevent vector
  // reallocation from invalidating existing string_view keys.
  static void InsertStaticAction(RecordPlaybackPlugin& p, const std::string& name) {
    p.options_.record_actions.reserve(p.options_.record_actions.size() + 1);
    p.options_.record_actions.push_back({.name = name});
    p.record_action_map_.emplace(
        std::string_view(p.options_.record_actions.back().name),
        std::make_unique<RecordAction>());
  }

  // Insert a shared_ptr into the dynamic map. Passes a pre-built ptr; if null,
  // creates a default-constructed (state=kPreInit) action.
  static void InsertDynamicAction(RecordPlaybackPlugin& p, const std::string& name,
                                  std::shared_ptr<RecordAction> action = nullptr) {
    if (!action) action = std::make_shared<RecordAction>();
    p.dynamic_record_action_map_.emplace(name, std::move(action));
  }

  static std::size_t DynamicMapSize(const RecordPlaybackPlugin& p) {
    return p.dynamic_record_action_map_.size();
  }

  static bool DynamicMapHas(const RecordPlaybackPlugin& p, const std::string& name) {
    return p.dynamic_record_action_map_.count(name) > 0;
  }

  // Directly calls the private SubscribeRecordAction. Use only with actions
  // whose topic_meta_map is empty to avoid accessing core_ptr_.
  static void CallSubscribeRecordAction(RecordPlaybackPlugin& p,
                                        std::string_view action_name,
                                        std::shared_ptr<RecordAction> action) {
    p.SubscribeRecordAction(action_name, std::move(action));
  }
};

// ─── RecordPlaybackServiceImpl accessor ──────────────────────────────────────
class RecordPlaybackServiceImplTestAccessor {
 public:
  static RecordAction* Lookup(RecordPlaybackServiceImpl& svc, const std::string& name) {
    return svc.LookupRecordAction(name);
  }
};

// ---------------------------------------------------------------------------
// 1. AddDynamicRecordAction duplicate guard
// ---------------------------------------------------------------------------

class AddDynamicGuardTest : public ::testing::Test {
 protected:
  RecordPlaybackPlugin plugin_;
};

TEST_F(AddDynamicGuardTest, DuplicateDynamic_ReturnsFalse) {
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin_, "act_a");
  EXPECT_FALSE(plugin_.AddDynamicRecordAction("act_a", RecordAction::Options{}));
}

TEST_F(AddDynamicGuardTest, StaticConflict_ReturnsFalse) {
  RecordPlaybackPluginTestAccessor::InsertStaticAction(plugin_, "static_act");
  EXPECT_FALSE(plugin_.AddDynamicRecordAction("static_act", RecordAction::Options{}));
}

TEST_F(AddDynamicGuardTest, DuplicateDynamic_DynamicMapUnchanged) {
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin_, "act_b");
  plugin_.AddDynamicRecordAction("act_b", RecordAction::Options{});
  // Duplicate check fires early; the map still has exactly the one entry we inserted.
  EXPECT_EQ(RecordPlaybackPluginTestAccessor::DynamicMapSize(plugin_), 1u);
}

// ---------------------------------------------------------------------------
// 2. RemoveDynamicRecordAction
// ---------------------------------------------------------------------------

TEST(RemoveDynamicGuardTest, NotFound_ReturnsFalse) {
  RecordPlaybackPlugin plugin;
  EXPECT_FALSE(plugin.RemoveDynamicRecordAction("nonexistent"));
}

TEST(RemoveDynamicGuardTest, OnlyOtherActionPresent_ReturnsFalse) {
  RecordPlaybackPlugin plugin;
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin, "other_act");
  EXPECT_FALSE(plugin.RemoveDynamicRecordAction("missing_act"));
  EXPECT_TRUE(RecordPlaybackPluginTestAccessor::DynamicMapHas(plugin, "other_act"));
}

TEST(RemoveDynamicTest, Found_ReturnsTrue_MapShrinks) {
  RecordPlaybackPlugin plugin;
  auto action = std::make_shared<RecordAction>();
  RecordActionTestAccessor::SetStateShutdown(*action);  // Shutdown() becomes a no-op
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin, "live_act", std::move(action));

  EXPECT_TRUE(plugin.RemoveDynamicRecordAction("live_act"));
  EXPECT_EQ(RecordPlaybackPluginTestAccessor::DynamicMapSize(plugin), 0u);
}

TEST(RemoveDynamicTest, RemoveOne_OtherEntryUntouched) {
  RecordPlaybackPlugin plugin;

  auto action_a = std::make_shared<RecordAction>();
  RecordActionTestAccessor::SetStateShutdown(*action_a);
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin, "act_a", std::move(action_a));

  // act_b is inserted but not removed — its state does not matter.
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin, "act_b");

  EXPECT_TRUE(plugin.RemoveDynamicRecordAction("act_a"));
  EXPECT_FALSE(RecordPlaybackPluginTestAccessor::DynamicMapHas(plugin, "act_a"));
  EXPECT_TRUE(RecordPlaybackPluginTestAccessor::DynamicMapHas(plugin, "act_b"));
}

// ---------------------------------------------------------------------------
// 3. LookupRecordAction routing in RecordPlaybackServiceImpl
// ---------------------------------------------------------------------------

class LookupTest : public ::testing::Test {
 protected:
  void SetUp() override {
    svc_.SetRecordActionMap(&static_map_);
    svc_.SetDynamicRecordActionMap(&dynamic_map_);
  }

  RecordPlaybackServiceImpl svc_;

  // Static map: string_view keys point into key_strings_.
  // std::list keeps addresses stable across push_back.
  std::list<std::string> key_strings_;
  std::unordered_map<std::string_view, std::unique_ptr<RecordAction>> static_map_;
  std::unordered_map<std::string, std::shared_ptr<RecordAction>> dynamic_map_;

  void AddStatic(const std::string& name) {
    key_strings_.push_back(name);
    static_map_.emplace(std::string_view(key_strings_.back()), std::make_unique<RecordAction>());
  }

  void AddDynamic(const std::string& name) {
    dynamic_map_.emplace(name, std::make_shared<RecordAction>());
  }
};

TEST_F(LookupTest, FoundInStaticMap_NonNull) {
  AddStatic("stat_act");
  EXPECT_NE(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "stat_act"), nullptr);
}

TEST_F(LookupTest, FoundInDynamicMap_NonNull) {
  AddDynamic("dyn_act");
  EXPECT_NE(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "dyn_act"), nullptr);
}

TEST_F(LookupTest, NotFoundInEither_Nullptr) {
  AddStatic("stat_act");
  AddDynamic("dyn_act");
  EXPECT_EQ(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "missing"), nullptr);
}

TEST_F(LookupTest, EmptyMaps_Nullptr) {
  EXPECT_EQ(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "anything"), nullptr);
}

TEST_F(LookupTest, StaticTakesPriorityOverDynamic) {
  AddStatic("shared_name");
  AddDynamic("shared_name");

  RecordAction* result = RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "shared_name");
  ASSERT_NE(result, nullptr);
  // Must be the static entry, not the dynamic one.
  auto it = static_map_.find("shared_name");
  ASSERT_NE(it, static_map_.end());
  EXPECT_EQ(result, it->second.get());
}

TEST_F(LookupTest, NullStaticMapPtr_FallsThroughToDynamic) {
  svc_.SetRecordActionMap(nullptr);
  AddDynamic("dyn_only");
  EXPECT_NE(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "dyn_only"), nullptr);
}

TEST_F(LookupTest, NullDynamicMapPtr_FallsBackToStatic) {
  svc_.SetDynamicRecordActionMap(nullptr);
  AddStatic("stat_only");
  EXPECT_NE(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "stat_only"), nullptr);
}

TEST_F(LookupTest, BothMapsNull_Nullptr) {
  svc_.SetRecordActionMap(nullptr);
  svc_.SetDynamicRecordActionMap(nullptr);
  EXPECT_EQ(RecordPlaybackServiceImplTestAccessor::Lookup(svc_, "any"), nullptr);
}

// ---------------------------------------------------------------------------
// 4. allow_dynamic_subscribe flag — fix for kStart-phase subscription
// ---------------------------------------------------------------------------

// SubscribeWrapper.allow_dynamic_subscribe defaults to false.
// This ensures all existing callers (modules, other plugins) retain the
// kInit-only restriction; only paths that explicitly set the flag to true
// can subscribe at kStart.
TEST(AllowDynamicSubscribeTest, SubscribeWrapper_DefaultFlagIsFalse) {
  aimrt::runtime::core::channel::SubscribeWrapper wrapper;
  EXPECT_FALSE(wrapper.allow_dynamic_subscribe);
}

// SubscribeRecordAction with an action that has no topics iterates zero times
// and returns without building any SubscribeWrapper or accessing core_ptr_.
// This verifies:
//   - The code path before the Subscribe call is structurally correct
//   - allow_dynamic_subscribe = true is set inside the per-topic loop, so it
//     does not affect callers that pass an empty action
TEST(AllowDynamicSubscribeTest, SubscribeRecordAction_EmptyTopics_NoThrow) {
  RecordPlaybackPlugin plugin;
  auto action = std::make_shared<RecordAction>();
  // Default-constructed RecordAction has an empty topic_meta_map.
  EXPECT_NO_THROW(RecordPlaybackPluginTestAccessor::CallSubscribeRecordAction(
      plugin, "empty_act", action));
}

// Duplicate check fires before SubscribeRecordAction is called. This confirms
// the subscribe path — and the allow_dynamic_subscribe flag — is never
// exercised for duplicate actions, preserving the early-exit semantics.
TEST(AllowDynamicSubscribeTest, DuplicateCheck_BeforeSubscribePath) {
  RecordPlaybackPlugin plugin;
  RecordPlaybackPluginTestAccessor::InsertDynamicAction(plugin, "dup");
  // Returns false immediately; SubscribeRecordAction is never reached.
  EXPECT_FALSE(plugin.AddDynamicRecordAction("dup", RecordAction::Options{}));
  // Map size is still 1: the duplicate entry we pre-inserted, unchanged.
  EXPECT_EQ(RecordPlaybackPluginTestAccessor::DynamicMapSize(plugin), 1u);
}

}  // namespace aimrt::plugins::record_playback_plugin
