#include <cerrno>
#include <cstdlib>
#include <optional>
#include <string>
#include <gtest/gtest.h>
#include "usv_px4_hitl/HitlTopicOnlyDiscovery.hh"

using usv_px4_hitl::HitlTopicOnlyDiscovery;

namespace {
class ScopedEnvironment {
public:
  ScopedEnvironment(const char *key, const char *value) : key_(key)
  {
    if (const char *before = std::getenv(key)) before_ = before;
    if (value) setenv(key, value, 1); else unsetenv(key);
  }
  ~ScopedEnvironment()
  {
    if (before_) setenv(key_.c_str(), before_->c_str(), 1);
    else unsetenv(key_.c_str());
  }
private:
  std::string key_;
  std::optional<std::string> before_;
};
}  // namespace

TEST(HitlTopicOnlyDiscovery, HoldsPrivatePortAndPreservesTopicPlane)
{
  ScopedEnvironment messages("GZ_DISCOVERY_MSG_PORT", "12317");
  ScopedEnvironment services("GZ_DISCOVERY_SRV_PORT", "12318");
  ScopedEnvironment partition("GZ_PARTITION", "hitl_discovery_unit");
  unsigned port = 0;
  {
    HitlTopicOnlyDiscovery isolation;
    port = isolation.Port();
    EXPECT_GT(port, 0u);
    EXPECT_NE(port, 12317u);
    EXPECT_NE(port, 12318u);
    EXPECT_EQ(std::getenv("GZ_DISCOVERY_SRV_PORT"), std::to_string(port));
    EXPECT_STREQ(std::getenv("GZ_DISCOVERY_MSG_PORT"), "12317");
    EXPECT_STREQ(std::getenv("GZ_PARTITION"), "hitl_discovery_unit");

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);
    const int exclusive = socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(exclusive, 0);
    EXPECT_EQ(bind(exclusive, reinterpret_cast<sockaddr *>(&address), sizeof(address)), -1);
    EXPECT_EQ(errno, EADDRINUSE);
    close(exclusive);

    // Match Gazebo Discovery's bind options: coexist with the held reservation.
    const int gazebo = socket(AF_INET, SOCK_DGRAM, 0);
    ASSERT_GE(gazebo, 0);
    const int reuse = 1;
    ASSERT_EQ(setsockopt(gazebo, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)), 0);
    ASSERT_EQ(setsockopt(gazebo, SOL_SOCKET, SO_REUSEPORT, &reuse, sizeof(reuse)), 0);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    EXPECT_EQ(bind(gazebo, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
    close(gazebo);
  }
  EXPECT_STREQ(std::getenv("GZ_DISCOVERY_SRV_PORT"), "12318");
  const int after = socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(after, 0);
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(port);
  EXPECT_EQ(bind(after, reinterpret_cast<sockaddr *>(&address), sizeof(address)), 0);
  close(after);
}

TEST(HitlTopicOnlyDiscovery, RestoresUnsetEnvironment)
{
  ScopedEnvironment messages("GZ_DISCOVERY_MSG_PORT", nullptr);
  ScopedEnvironment services("GZ_DISCOVERY_SRV_PORT", nullptr);
  {
    HitlTopicOnlyDiscovery isolation;
    EXPECT_NE(std::getenv("GZ_DISCOVERY_SRV_PORT"), nullptr);
    EXPECT_EQ(std::getenv("GZ_DISCOVERY_MSG_PORT"), nullptr);
  }
  EXPECT_EQ(std::getenv("GZ_DISCOVERY_SRV_PORT"), nullptr);
}

TEST(HitlTopicOnlyDiscovery, InvalidConfigurationCannotSilentlyChangeDiscovery)
{
  ScopedEnvironment services("GZ_DISCOVERY_SRV_PORT", "12318");
  for (const auto *value : {"", "0", "-1", "65536", "12x", "12317 "}) {
    ScopedEnvironment messages("GZ_DISCOVERY_MSG_PORT", value);
    EXPECT_THROW(HitlTopicOnlyDiscovery{}, std::invalid_argument);
    EXPECT_STREQ(std::getenv("GZ_DISCOVERY_SRV_PORT"), "12318");
  }
}
