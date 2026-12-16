#pragma once

#include <deque>
#include <functional>
#include <mutex>

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "pf_driver/pf/pf_packet_reader.h"
#include "pf_interfaces/msg/pfr2000_header.hpp"
#include "pf_interfaces/msg/pfr2300_header.hpp"

class PFDataPublisher : public PFPacketReader
{
public:
  PFDataPublisher(std::shared_ptr<ScanConfig> config, std::shared_ptr<ScanParameters> params);

  virtual void read(PFR2000Packet_A& packet);
  virtual void read(PFR2000Packet_B& packet);
  virtual void read(PFR2000Packet_C& packet);
  virtual void read(PFR2300Packet_C1& packet);

  virtual bool start();

  virtual bool stop();

  // Called for every complete scan with its stamp and the scan frequency [Hz] of its packets, from the thread that
  // reads the packets
  using ScanCallback = std::function<void(const rclcpp::Time& stamp, double scan_frequency)>;
  void set_scan_callback(ScanCallback callback);

protected:
  std::string frame_id_;
  // starting with 'true' suppresses log message about incomplete scan before first output
  bool reported_drop_ = true;
  uint16_t scan_number_ = 0;
  uint16_t count_points_current_scan_ = 0;

  sensor_msgs::msg::LaserScan::SharedPtr msg_ = nullptr;
  std::mutex q_mutex_;

  std::shared_ptr<ScanConfig> config_ = nullptr;
  std::shared_ptr<ScanParameters> params_ = nullptr;
  ScanCallback scan_callback_;

  bool check_status(uint32_t status_flags);

  template <typename T>
  void update_timesync(T& packet);

  template <typename T>
  void to_msg_queue(T& packet, uint16_t layer_idx = 0, int layer_inclination = 0);

  virtual void handle_scan(sensor_msgs::msg::LaserScan::SharedPtr msg, uint16_t layer_idx, int layer_inclination,
                           bool apply_correction = true) = 0;

  virtual void resetCurrentScans()
  {
  }

  virtual void publish_header(pf_interfaces::msg::PFR2000Header& header)
  {
  }

  virtual void publish_header(pf_interfaces::msg::PFR2300Header& header)
  {
  }
};
