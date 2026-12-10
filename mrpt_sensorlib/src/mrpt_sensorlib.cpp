/* +------------------------------------------------------------------------+
   |                             mrpt_sensors                               |
   |                                                                        |
   | Copyright (c) 2017-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_sensors                      |
   |                                                                        |
   | Redistribution and use in source and binary forms, with or without     |
   | modification, are permitted provided that the following conditions     |
   | are met:                                                               |
   |                                                                        |
   | 1. Redistributions of source code must retain the above copyright      |
   |    notice, this list of conditions and the following disclaimer.       |
   |                                                                        |
   | 2. Redistributions in binary form must reproduce the above copyright   |
   |    notice, this list of conditions and the following disclaimer in the |
   |    documentation and/or other materials provided with the distribution.|
   |                                                                        |
   | 3. Neither the name of the copyright holder nor the names of its       |
   |    contributors may be used to endorse or promote products derived     |
   |    from this software without specific prior written permission.       |
   |                                                                        |
   | THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS    |
   | "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT      |
   | LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR  |
   | A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT   |
   | HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, |
   | SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT       |
   | LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,  |
   | DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY  |
   | THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT    |
   | (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE  |
   | OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.   |
   |                                                                        |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   | SPDX-License-Identifier: BSD-3-Clause                                  |
   +------------------------------------------------------------------------+ */

#include "mrpt_sensorlib/mrpt_sensorlib.h"

#include <mrpt/config/CConfigFile.h>
#include <mrpt/config/CConfigFileMemory.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/system/string_utils.h>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

// MRPT -> ROS bridge:
#include <mrpt/ros2bridge/gps.h>
#include <mrpt/ros2bridge/image.h>
#include <mrpt/ros2bridge/imu.h>
#include <mrpt/ros2bridge/point_cloud2.h>
#include <mrpt/ros2bridge/pose.h>
#include <mrpt/ros2bridge/time.h>

#include <exception>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sstream>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mrpt_sensors
{
std::string short_error_message(const std::string& what)
{
  const std::string tag = "Message:";
  if (const size_t pos = what.find(tag); pos != std::string::npos)
  {
    const size_t start = pos + tag.size();
    const std::string msg = mrpt::system::trim(what.substr(start, what.find('\n', start) - start));
    if (!msg.empty())
    {
      return msg;
    }
  }

  // Otherwise, the first line other than the MRPT exception banner:
  std::istringstream lines(what);
  for (std::string line; std::getline(lines, line);)
  {
    line = mrpt::system::trim(line);
    if (!line.empty() && line.rfind("====", 0) != 0 && line != tag)
    {
      return line;
    }
  }

  // Never empty, since an empty error means "no error" to the callers:
  return "Unknown error";
}

GenericSensorNode::GenericSensorNode(const std::string& nodeName) : Node(nodeName)
{
  tf_bc_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
  tf_static_bc_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(*this);
  stamp_node_start_ = mrpt::Clock::nowDouble();
}

GenericSensorNode::~GenericSensorNode() {}

void GenericSensorNode::init()
{
  try
  {
    std::string cfgfilename{"sensor.ini"}, cfg_section{"SENSOR1"};

    // Load parameters:
    this->declare_parameter("config_file", cfgfilename);
    this->declare_parameter("config_section", cfg_section);
    cfgfilename = this->get_parameter("config_file").as_string();
    cfg_section = this->get_parameter("config_section").as_string();

    mrpt::config::CConfigFile iniFile(cfgfilename);
    init(iniFile, {cfg_section});
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Exception in GenericSensorNode::init(): " << e.what());
    return;
  }
}

namespace
{
// https://stackoverflow.com/a/1494435/1631514
void text_replace(std::string& str, const std::string& oldStr, const std::string& newStr)
{
  std::string::size_type pos = 0u;
  while ((pos = str.find(oldStr, pos)) != std::string::npos)
  {
    str.replace(pos, oldStr.length(), newStr);
    pos += newStr.length();
  }
}
}  // namespace

void GenericSensorNode::init(
    const char* templateText, const std::vector<TemplateParameter>& rosParams,
    const std::vector<std::string>& sections)
{
  using namespace std::string_literals;

  std::string text = templateText;

  // replace variables:
  for (const auto& p : rosParams)
  {
    if (!this->has_parameter(p.ros_param_name))
    {
      this->declare_parameter<std::string>(p.ros_param_name, p.default_value);
    }

    const std::string val = this->get_parameter(p.ros_param_name).as_string();

    if (p.required && val == p.default_value)
      THROW_EXCEPTION_FMT(
          "ROS 2 parameter '%s' was required for this sensor template "
          "but it was not defined.",
          p.ros_param_name.c_str());

    // replace: '${VARIABLE}' --> 'VALUE'
    text_replace(text, "${"s + p.template_variable + "}"s, val);
  }

  RCLCPP_DEBUG_STREAM(this->get_logger(), "init() with templated config block:\n" << text);

  mrpt::config::CConfigFileMemory cfg(text);
  init(cfg, sections);
}

void GenericSensorNode::init(
    const mrpt::config::CConfigFileBase& config, const std::vector<std::string>& sections)
{
  try
  {
    // ----------------- Common ROS 2 params -----------------
    this->declare_parameter("out_rawlog_prefix", out_rawlog_prefix_);
    out_rawlog_prefix_ = this->get_parameter("out_rawlog_prefix").as_string();

    this->declare_parameter("publish_mrpt_obs_topic", publish_mrpt_obs_topic_);
    publish_mrpt_obs_topic_ = this->get_parameter("publish_mrpt_obs_topic").as_string();

    this->declare_parameter("publish_topic", publish_topic_);
    publish_topic_ = this->get_parameter("publish_topic").as_string();

    this->declare_parameter("sensor_frame_id", sensor_frame_id_);
    sensor_frame_id_ = this->get_parameter("sensor_frame_id").as_string();

    this->declare_parameter("robot_frame_id", robot_frame_id_);
    robot_frame_id_ = this->get_parameter("robot_frame_id").as_string();

    this->declare_parameter("publish_sensor_pose_tf", publish_sensor_pose_tf_);
    publish_sensor_pose_tf_ = this->get_parameter("publish_sensor_pose_tf").as_bool();

    this->declare_parameter("diag_startup_timeout", diag_startup_timeout_);
    diag_startup_timeout_ = this->get_parameter("diag_startup_timeout").as_double();

    this->declare_parameter("diag_expected_rate", diag_expected_rate_);
    diag_expected_rate_ = this->get_parameter("diag_expected_rate").as_double();

    this->declare_parameter("retry_on_error_delay", retry_on_error_delay_);
    retry_on_error_delay_ = this->get_parameter("retry_on_error_delay").as_double();

    // ----------------- End of common ROS 2 params -----------------

    diag_updater_.setHardwareID(this->get_name());
    diag_updater_.add("Sensor status", this, &GenericSensorNode::diag_callback);

    // For each defined sensor:
    for (const auto& section : sections)
    {
      // Call sensor factory:
      std::string driver_name = config.read_string(section, "driver", "", true);
      auto sensor = mrpt::hwdrivers::CGenericSensor::createSensorPtr(driver_name);
      if (!sensor)
      {
        RCLCPP_ERROR_STREAM(
            this->get_logger(), "Sensor class name not recognized: " << driver_name);
        return;
      }

      sensors_.push_back(sensor);
      sensors_state_.emplace_back();

      // Load common & sensor-specific parameters:
      sensor->loadConfig(config, section);

      // Initialize sensor. A device not available yet (e.g. unplugged) must
      // not prevent the other sensors from starting: run() will retry.
      try
      {
        sensor->initialize();
        sensors_state_.back().initialized = true;
      }
      catch (const std::exception& e)
      {
        on_sensor_error(sensors_.size() - 1, e.what());
      }

      // Custom init:
      if (init_sensor_specific) init_sensor_specific();
    }

    // Open rawlog file, if enabled:
    if (!out_rawlog_prefix_.empty())
    {
      // Build full rawlog file name:
      std::string rawlog_postfix = "_";
      mrpt::system::TTimeParts parts;
      mrpt::system::timestampToParts(mrpt::Clock::now(), parts, true);
      rawlog_postfix += mrpt::format(
          "%04u-%02u-%02u_%02uh%02um%02us.rawlog", (unsigned int)parts.year,
          (unsigned int)parts.month, (unsigned int)parts.day, (unsigned int)parts.hour,
          (unsigned int)parts.minute, (unsigned int)parts.second);

      rawlog_postfix = mrpt::system::fileNameStripInvalidChars(rawlog_postfix);

      const std::string fil = out_rawlog_prefix_ + rawlog_postfix;

      RCLCPP_INFO(this->get_logger(), "Writing rawlog to file: `%s`", fil.c_str());

      out_rawlog_.emplace(fil);
      ASSERT_(out_rawlog_->is_open());
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_STREAM(this->get_logger(), "Exception in GenericSensorNode::init(): " << e.what());
    return;
  }
}

void GenericSensorNode::run()
{
  if (sensors_.empty() || !sensors_.at(0))
  {
    RCLCPP_ERROR(this->get_logger(), "Aborting: sensor object was not properly initialized.");
    return;
  }
  const double rate = sensors_.at(0)->getProcessRate();
  RCLCPP_INFO(this->get_logger(), "Starting run() at %.02f Hz", rate);

  // A single executor for the whole loop, instead of creating one per spin:
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(this->get_node_base_interface());

  rclcpp::Rate loop_rate(rate);
  while (rclcpp::ok())
  {
    for (size_t i = 0; i < sensors_.size() && rclcpp::ok(); i++)
    {
      auto& sensor = sensors_.at(i);
      auto& state = sensors_state_.at(i);

      // Sensors in error are left alone until their retry time:
      if (!state.last_error.empty() && mrpt::Clock::nowDouble() < state.next_retry_stamp)
      {
        continue;
      }

      try
      {
        if (!state.initialized)
        {
          sensor->initialize();
          state.initialized = true;
        }
        sensor->doProcess();
      }
      catch (const std::exception& e)
      {
        on_sensor_error(i, e.what());
        continue;
      }

      if (!state.last_error.empty())
      {
        RCLCPP_INFO_STREAM(
            this->get_logger(), "Sensor '" << sensor->getSensorLabel() << "' recovered.");
        state.last_error.clear();
        diag_updater_.force_update();
      }

      // The context is no longer valid after CTRL+C:
      if (!rclcpp::ok())
      {
        break;
      }

      // Get new observations
      const mrpt::hwdrivers::CGenericSensor::TListObservations lstObjs = sensor->getObservations();

      for (const auto& [t, obj] : lstObjs)
      {
        auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj);
        ASSERT_(obs);
        // A malformed observation must not bring the whole node down:
        try
        {
          process_observation(obs);
        }
        catch (const std::exception& e)
        {
          RCLCPP_ERROR_STREAM(this->get_logger(), "Exception processing observation: " << e.what());
        }
      }
    }

    if (!rclcpp::ok())
    {
      break;
    }
    executor.spin_some();
    loop_rate.sleep();
  }
}

void GenericSensorNode::on_sensor_error(size_t index, const std::string& what)
{
  auto& state = sensors_state_.at(index);
  const std::string shortMsg = short_error_message(what);
  const bool isRepeated = (shortMsg == state.last_error);
  state.last_error = shortMsg;
  state.next_retry_stamp = mrpt::Clock::nowDouble() + retry_on_error_delay_;

  // Full details (e.g. backtraces) only once; a single line while it persists:
  if (isRepeated)
  {
    RCLCPP_ERROR_STREAM(
        this->get_logger(), "Sensor '" << sensors_.at(index)->getSensorLabel()
                                       << "' still failing: " << shortMsg << " (retrying in "
                                       << retry_on_error_delay_ << " s)");
    return;
  }

  RCLCPP_ERROR_STREAM(
      this->get_logger(), "Error in sensor '" << sensors_.at(index)->getSensorLabel()
                                              << "': " << what << "\nRetrying every "
                                              << retry_on_error_delay_ << " s...");
  diag_updater_.force_update();
}

void GenericSensorNode::process_observation(const mrpt::obs::CObservation::Ptr& o)
{
  const double tNow = mrpt::Clock::nowDouble();
  if (stamp_last_obs_ > 0)
  {
    const double dt = tNow - stamp_last_obs_;
    if (dt > 0)
    {
      // Exponential moving average of instantaneous rate
      const double alpha = 0.1;
      diag_obs_rate_ = (1.0 - alpha) * diag_obs_rate_ + alpha * (1.0 / dt);
    }
  }
  stamp_last_obs_ = tNow;
  obs_count_++;
  // Diagnostics go out at the updater period, not once per observation: a
  // high-rate sensor would flood /diagnostics.

  // generic MRPT observation object:
  if (!publish_mrpt_obs_topic_.empty())
  {
    if (!obs_publisher_)
    {
      // QoS following REP-2003:
      // See: https://ros.org/reps/rep-2003.html
      obs_publisher_ = this->create_publisher<mrpt_msgs::msg::GenericObservation>(
          publish_mrpt_obs_topic_, rclcpp::SystemDefaultsQoS());

      RCLCPP_INFO_STREAM(
          this->get_logger(), "Created publisher for topic: " << publish_mrpt_obs_topic_);
    }

    mrpt_msgs::msg::GenericObservation msg;
    msg.header.frame_id = sensor_frame_id_;
    try
    {
      msg.header.stamp = mrpt::ros2bridge::toROS(o->timestamp);
    }
    catch (const std::exception& e)
    {  // Stamps may lead to negative ROS times for edge cases (initializing
       // GPS systems...)
      msg.header.stamp = get_clock()->now();
    }
    mrpt::serialization::ObjectToOctetVector(o.get(), msg.data);
    obs_publisher_->publish(msg);
  }

  // The sensor pose is fixed: published as a static transform, again only if it changes
  if (publish_sensor_pose_tf_ && robot_frame_id_ != sensor_frame_id_ &&
      (!last_published_sensor_pose_ || *last_published_sensor_pose_ != o->sensorPose()))
  {
    ASSERT_(!robot_frame_id_.empty());
    ASSERT_(!sensor_frame_id_.empty());

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = get_clock()->now();
    tf.header.frame_id = robot_frame_id_;
    tf.child_frame_id = sensor_frame_id_;

    // Set translation
    tf.transform = tf2::toMsg(mrpt::ros2bridge::toROS_tfTransform(o->sensorPose()));

    // Publish the transform
    tf_static_bc_->sendTransform(tf);

    last_published_sensor_pose_ = o->sensorPose();
  }

  // Save to .rawlog?
  if (out_rawlog_.has_value())
  {
    auto out_arch = mrpt::serialization::archiveFrom(*out_rawlog_);
    out_arch << *o;
  }

  // custom handling?
  if (custom_process_sensor)
  {
    custom_process_sensor(o);
    return;
  }

  // specific ROS messages:
  if (auto oGPS = std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(o); oGPS)
  {
    process(*oGPS);
  }
  else if (auto oIMU = std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o); oIMU)
  {
    process(*oIMU);
  }
}

std_msgs::msg::Header GenericSensorNode::create_header(const mrpt::obs::CObservation& o)
{
  std_msgs::msg::Header header;
  header.frame_id = sensor_frame_id_;
  try
  {
    header.stamp = mrpt::ros2bridge::toROS(o.timestamp);
  }
  catch (const std::exception& e)
  {  // Stamps may lead to negative ROS times for edge cases (initializing
     // GPS systems...)
    header.stamp = get_clock()->now();
  }

  return header;
}

void GenericSensorNode::process(const mrpt::obs::CObservationGPS& o)
{
  ensure_publisher_exists<sensor_msgs::msg::NavSatFix>(gps_publisher_);

#if 0
    std::stringstream ss;
    o.getDescriptionAsText(ss);
    RCLCPP_DEBUG_STREAM(this->get_logger(), ss.str());
#endif

  auto header = create_header(o);

  auto msg = sensor_msgs::msg::NavSatFix();
  bool valid = mrpt::ros2bridge::toROS(o, header, msg);
  if (!valid) return;

  gps_publisher_->publish(msg);
}

void GenericSensorNode::process(const mrpt::obs::CObservationIMU& o)
{
  ensure_publisher_exists<sensor_msgs::msg::Imu>(imu_publisher_);

  auto header = create_header(o);

  auto msg = sensor_msgs::msg::Imu();
  bool valid = mrpt::ros2bridge::toROS(o, header, msg);
  if (!valid) return;

  imu_publisher_->publish(msg);

  if (!o.has(mrpt::obs::IMU_MAG_X) || !o.has(mrpt::obs::IMU_MAG_Y) || !o.has(mrpt::obs::IMU_MAG_Z))
  {
    return;
  }
  ensure_publisher_exists<sensor_msgs::msg::MagneticField>(mag_publisher_, "/mag");

  // MRPT keeps the field in gauss, in the sensor axes; ROS expects tesla.
  // The covariance stays zero: unknown.
  constexpr double GAUSS_TO_TESLA = 1e-4;
  auto magMsg = sensor_msgs::msg::MagneticField();
  magMsg.header = header;
  magMsg.magnetic_field.x = o.get(mrpt::obs::IMU_MAG_X) * GAUSS_TO_TESLA;
  magMsg.magnetic_field.y = o.get(mrpt::obs::IMU_MAG_Y) * GAUSS_TO_TESLA;
  magMsg.magnetic_field.z = o.get(mrpt::obs::IMU_MAG_Z) * GAUSS_TO_TESLA;
  mag_publisher_->publish(magMsg);
}

void GenericSensorNode::diag_callback(diagnostic_updater::DiagnosticStatusWrapper& stat)
{
  const double tNow = mrpt::Clock::nowDouble();
  const double elapsed = tNow - stamp_node_start_;

  std::string errors;
  for (size_t i = 0; i < sensors_state_.size(); i++)
  {
    if (sensors_state_[i].last_error.empty())
    {
      continue;
    }
    if (!errors.empty())
    {
      errors += " | ";
    }
    errors += "[" + sensors_.at(i)->getSensorLabel() + "] " + sensors_state_[i].last_error;
  }

  if (!errors.empty())
  {
    stat.summaryf(
        diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Sensor error (retrying every %.1f s): %s",
        retry_on_error_delay_, errors.c_str());
  }
  else if (obs_count_ == 0)
  {
    if (elapsed < diag_startup_timeout_)
    {
      stat.summary(
          diagnostic_msgs::msg::DiagnosticStatus::WARN,
          "Sensor initializing, waiting for first observation...");
    }
    else
    {
      stat.summary(
          diagnostic_msgs::msg::DiagnosticStatus::ERROR,
          "No observations received - sensor may not be connected.");
    }
  }
  else
  {
    const double age = tNow - stamp_last_obs_;
    const double stale_threshold = 3.0 / std::max(diag_expected_rate_, 0.01);

    if (age > stale_threshold)
    {
      stat.summaryf(
          diagnostic_msgs::msg::DiagnosticStatus::ERROR,
          "No observations for %.1f s - sensor may have disconnected.", age);
    }
    else if (diag_obs_rate_ < 0.5 * diag_expected_rate_)
    {
      stat.summaryf(
          diagnostic_msgs::msg::DiagnosticStatus::WARN,
          "Rate %.2f Hz is below 50%% of expected %.2f Hz.", diag_obs_rate_, diag_expected_rate_);
    }
    else
    {
      stat.summaryf(
          diagnostic_msgs::msg::DiagnosticStatus::OK, "OK - %.2f Hz (expected %.2f Hz).",
          diag_obs_rate_, diag_expected_rate_);
    }
  }

  stat.add("Observations received", obs_count_);
  stat.add("Measured rate (Hz)", diag_obs_rate_);
  stat.add("Expected rate (Hz)", diag_expected_rate_);
  stat.add("Seconds since last obs", (obs_count_ > 0) ? (tNow - stamp_last_obs_) : -1.0);
  stat.add("Startup timeout (s)", diag_startup_timeout_);
}

}  // namespace mrpt_sensors
