//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * The compasses of SCALED_IMU, SCALED_IMU2 and SCALED_IMU3 each come out on
 * their own topic, and the secondary messages change nothing on ~/data_raw or
 * ~/mag.
 */

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/imu.cpp"  // NOLINT(build/include)

using namespace std::chrono_literals;  // NOLINT

using mavlink::common::msg::SCALED_IMU;
using mavlink::common::msg::SCALED_IMU2;
using mavlink::common::msg::SCALED_IMU3;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::MagneticField;

namespace mavros
{
namespace uas
{

template<class Msg>
struct Received
{
  std::mutex mutex;
  std::vector<Msg> msgs;

  size_t size()
  {
    std::lock_guard<std::mutex> lock(mutex);
    return msgs.size();
  }
};

class ImuMagTest : public TestUAS
{
public:
  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::IMUPlugin> plugin;
  Received<MagneticField> mag, mag2, mag3;
  Received<Imu> raw;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;

  template<class Msg>
  void listen(const rclcpp::Node::SharedPtr & node, const std::string & topic, Received<Msg> & into)
  {
    const std::string name = std::string(plugin->get_node()->get_fully_qualified_name()) + topic;
    subs.push_back(
      node->create_subscription<Msg>(
        name, rclcpp::SensorDataQoS(), [&into](const typename Msg::SharedPtr m) {
          std::lock_guard<std::mutex> lock(into.mutex);
          into.msgs.push_back(*m);
        }));
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (node->count_publishers(name) == 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(5ms);
    }
    ASSERT_EQ(1u, node->count_publishers(name)) << name;
  }

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(1, 1);
    uas->update_connection_status(true);
    plugin = std::make_shared<mavros::std_plugins::IMUPlugin>(uas.get());
    register_plugin(uas, plugin);
    auto client = make_client_node("imu_mag_client");
    listen(client, "/mag", mag);
    listen(client, "/mag2", mag2);
    listen(client, "/mag3", mag3);
    listen(client, "/data_raw", raw);
    start_spin();
  }

  void TearDown() override
  {
    stop_spin();
    subs.clear();
  }

  template<class ScaledImu>
  void send(int16_t x, int16_t y, int16_t z)
  {
    ScaledImu imu{};
    imu.time_boot_ms = 1000;
    imu.zacc = -1000;
    imu.xmag = x;
    imu.ymag = y;
    imu.zmag = z;
    auto msg = convert_message(imu);
    msg.sysid = 1;
    msg.compid = 1;
    route(uas, &msg, mavconn::Framing::ok);
  }

  //! Sends until each topic has heard something, so that discovery costs no message.
  template<class Fn>
  bool until(Fn done, const std::function<void()> & send_once)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < deadline) {
      send_once();
      std::this_thread::sleep_for(20ms);
      if (done()) {
        return true;
      }
    }
    return false;
  }
};

// milligauss, forward-right-down in; tesla, forward-left-up out.
void expect_field(const MagneticField & m, double x, double y, double z)
{
  EXPECT_NEAR(x * 1e-7, m.magnetic_field.x, 1e-12);
  EXPECT_NEAR(-y * 1e-7, m.magnetic_field.y, 1e-12);
  EXPECT_NEAR(-z * 1e-7, m.magnetic_field.z, 1e-12);
}

TEST_F(ImuMagTest, each_compass_has_its_own_topic)
{
  ASSERT_TRUE(
    until(
      [this]() {return mag.size() && mag2.size() && mag3.size() && raw.size();},
      [this]() {
        send<SCALED_IMU>(100, 20, 400);
        send<SCALED_IMU2>(-110, 30, 410);
        send<SCALED_IMU3>(120, -40, 420);
      }));
  stop_spin();
  for (const auto & m : mag.msgs) {
    expect_field(m, 100, 20, 400);
  }
  for (const auto & m : mag2.msgs) {
    expect_field(m, -110, 30, 410);
  }
  for (const auto & m : mag3.msgs) {
    expect_field(m, 120, -40, 420);
  }
  EXPECT_EQ(mag.msgs.front().header.frame_id, mag2.msgs.front().header.frame_id);
}

TEST_F(ImuMagTest, a_secondary_imu_gives_its_compass_alone)
{
  ASSERT_TRUE(
    until(
      [this]() {return mag2.size() > 5 && mag3.size() > 5;},
      [this]() {
        send<SCALED_IMU2>(-110, 30, 410);
        send<SCALED_IMU3>(120, -40, 420);
      }));
  EXPECT_EQ(0u, mag.size());
  EXPECT_EQ(0u, raw.size());
}

TEST_F(ImuMagTest, an_imu_without_a_compass_gives_none)
{
  ASSERT_TRUE(
    until(
      [this]() {return mag2.size() > 5;},
      [this]() {
        send<SCALED_IMU2>(-110, 30, 410);
        send<SCALED_IMU3>(0, 0, 0);
      }));
  EXPECT_EQ(0u, mag3.size());
}

}   // namespace uas
}   // namespace mavros

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  mavros::uas::TestUAS::Init();
  int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
