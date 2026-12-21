#include <memory>
#include <string>
#include <gtest/gtest.h>
#include "usv_px4_hitl/HitlThrusterGate.hh"

using usv_px4_hitl::HitlGuardConfig;

namespace {
auto Plugin()
{
  auto result = std::make_shared<sdf::Element>();
  result->SetName("plugin");
  return result;
}
void Field(const sdf::ElementPtr &plugin, const std::string &key, const std::string &value)
{
  auto child = std::make_shared<sdf::Element>();
  child->SetName(key);
  child->AddValue("string", value, true);
  plugin->InsertElement(child);
}
auto Enabled()
{
  auto plugin = Plugin();
  Field(plugin, "hitl_guard_enabled", "true");
  Field(plugin, "hitl_mavlink_source", "/test/fcu");
  Field(plugin, "hitl_sensor_health", "/test/health");
  return plugin;
}
}  // namespace

TEST(HitlGuardConfig, DisabledByDefaultAndExplicitInputsRequired)
{
  EXPECT_FALSE(HitlGuardConfig::Read(Plugin()).enabled);
  auto plugin = Plugin();
  Field(plugin, "hitl_guard_enabled", "true");
  EXPECT_THROW(HitlGuardConfig::Read(plugin), std::invalid_argument);
  const auto config = HitlGuardConfig::Read(Enabled());
  EXPECT_TRUE(config.enabled);
  EXPECT_EQ(config.commandMs, 200);
  EXPECT_EQ(config.heartbeatMs, 1500);
  EXPECT_EQ(config.sensorMs, 200);
}

TEST(HitlGuardConfig, MalformedSettingsNeverFallBackToUnguardedMode)
{
  for (const auto &value : {"yes", "tru", "", "2"}) {
    auto plugin = Plugin();
    Field(plugin, "hitl_guard_enabled", value);
    EXPECT_THROW(HitlGuardConfig::Read(plugin), std::invalid_argument);
  }
  for (const auto &value : {"nan", "200ms", "1.5", "-1", "0", "1001", "2147483648"}) {
    auto plugin = Enabled();
    Field(plugin, "hitl_command_timeout_ms", value);
    EXPECT_THROW(HitlGuardConfig::Read(plugin), std::invalid_argument);
  }
}
