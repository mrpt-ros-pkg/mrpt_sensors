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

#pragma once

//
#include <mrpt/config/CConfigFileBase.h>
#include <mrpt/hwdrivers/CGenericSensor.h>
#include <mrpt/io/CFileGZOutputStream.h>
#include <mrpt/math/TPose3D.h>
#include <mrpt/obs/obs_frwds.h>

//
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

//

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <mrpt_msgs/msg/generic_observation.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace mrpt_sensors
{
/// Returns the one-line message of an exception text, without the MRPT
/// exception banner nor the call stack, for logs and diagnostics.
std::string short_error_message(const std::string& what);

class GenericSensorNode : public rclcpp::Node
{
 public:
  explicit GenericSensorNode(const std::string& nodeName = "generic_sensor_node");

  ~GenericSensorNode();

  /// Initialize from INI file and section given by ROS2 parameters:
  void init();

  struct TemplateParameter
  {
    std::string ros_param_name;
    std::string template_variable;
    std::string default_value;
    bool required;
  };

  /// Initialize from the given template text with a set of ROS2 parameters:
  void init(
      const char* templateText, const std::vector<TemplateParameter>& rosParams,
      const std::vector<std::string>& sections = {"SENSOR"});

  /// Initialize from the given configuration source:
  void init(
      const mrpt::config::CConfigFileBase& config,
      const std::vector<std::string>& sections = {"SENSOR"});

  void run();

  /// Once the observation is published as MRPT CObservation (if enabled),
  /// it will be published as a ROS message by process_observation(), unless
  /// a derived class implements this to handle it in a particular way.
  std::function<void(const mrpt::obs::CObservation::Ptr&)> custom_process_sensor;

  std::function<void()> init_sensor_specific;

  // Public members and variables for easy access from functors in
  // sensor-specific nodes
  template <class MSG_T, class PUB_T>
  void ensure_publisher_exists(PUB_T& pub, const std::string& topicSuffix = "")
  {
    if (!pub)
    {
      // QoS following REP-2003:
      // See: https://ros.org/reps/rep-2003.html
      pub =
          this->create_publisher<MSG_T>(publish_topic_ + topicSuffix, rclcpp::SystemDefaultsQoS());

      RCLCPP_INFO_STREAM(
          this->get_logger(), "Created publisher for topic: " << publish_topic_ + topicSuffix);
    }
  }

  std_msgs::msg::Header create_header(const mrpt::obs::CObservation& o);

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  /// IMUs with a magnetometer: `<publish_topic>/mag`
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_publisher_;
  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> images_publisher_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_bc_;  //!< For sensor-specific transforms
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_bc_;  //!< The sensor pose

  const auto sensor_frame_id() const { return sensor_frame_id_; }
  const auto publish_topic() const { return publish_topic_; }

  /// Get access to the underlying MRPT sensors (use with caution)
  /// @return Vector of sensor pointers
  const std::vector<mrpt::hwdrivers::CGenericSensor::Ptr>& sensors() const { return sensors_; }

  /// Get a sensor by index, cast to the specified type
  /// @tparam T The sensor type to cast to (e.g., mrpt::hwdrivers::CGPSInterface)
  /// @param index Sensor index (0-based)
  /// @return Pointer to the sensor, or nullptr if index invalid or cast fails
  template <typename T>
  T* getSensor(size_t index = 0)
  {
    if (index >= sensors_.size())
    {
      return nullptr;
    }
    return dynamic_cast<T*>(sensors_[index].get());
  }

  /// The diagnostics updater of this node, to add sensor-specific tasks.
  diagnostic_updater::Updater& diagnostics() { return diag_updater_; }

 private:
  // ----------------- ROS 2 params -----------------
  std::string out_rawlog_prefix_;
  std::optional<mrpt::io::CFileGZOutputStream> out_rawlog_;

  std::string sensor_frame_id_ = "sensor";
  std::string robot_frame_id_ = "base_link";
  bool publish_sensor_pose_tf_ = true;

  std::string publish_mrpt_obs_topic_ = "sensor_mrpt";
  std::string publish_topic_ = "sensor";

  // -----------------------------------------------

  std::vector<mrpt::hwdrivers::CGenericSensor::Ptr> sensors_;

  /// Error and retry state of each entry in sensors_, so a failing sensor
  /// does not stop the others.
  struct SensorRunState
  {
    bool initialized = false;
    std::string last_error;  //!< non-empty while in retry-after-error state
    double next_retry_stamp = 0;
  };
  std::vector<SensorRunState> sensors_state_;

  /// Sensor pose last sent to /tf_static: it is sent again only if it changes
  std::optional<mrpt::math::TPose3D> last_published_sensor_pose_;

  rclcpp::Publisher<mrpt_msgs::msg::GenericObservation>::SharedPtr obs_publisher_;

  void process_observation(const mrpt::obs::CObservation::Ptr& o);

  void process(const mrpt::obs::CObservationGPS& o);
  void process(const mrpt::obs::CObservationIMU& o);

  // ----------------- Diagnostics -----------------
  diagnostic_updater::Updater diag_updater_{this};
  double diag_startup_timeout_ = 30.0;  // [s] ROS 2 param
  double diag_expected_rate_ = 1.0;  // [Hz] ROS 2 param
  double retry_on_error_delay_ = 5.0;  // [s] ROS 2 param

  double stamp_node_start_ = 0;
  double stamp_last_obs_ = 0;
  uint64_t obs_count_ = 0;
  double diag_obs_rate_ = 0;  // smoothed obs rate [Hz]

  void on_sensor_error(size_t index, const std::string& what);

  void diag_callback(diagnostic_updater::DiagnosticStatusWrapper& stat);
};
}  // namespace mrpt_sensors