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

#include <mrpt/core/Clock.h>
#include <mrpt/core/bits_math.h>  // square()
#include <mrpt/core/format.h>
#include <mrpt/core/get_env.h>
#include <mrpt/hwdrivers/CGPSInterface.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/gnss_messages_novatel.h>
#include <mrpt/ros2bridge/gps.h>
#include <mrpt/ros2bridge/time.h>
#include <mrpt/system/COutputLogger.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <memory>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <novatel_oem6_msgs/msg/bestpos.hpp>
#include <novatel_oem6_msgs/msg/detail/inscovs__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/inspvas__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/ionutc__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/mark2_time__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/markpos__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/marktime__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/rawephem__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/rawimus__struct.hpp>
#include <novatel_oem6_msgs/msg/detail/rxstatus__struct.hpp>
#include <novatel_oem6_msgs/msg/inscovs.hpp>
#include <novatel_oem6_msgs/msg/inspvas.hpp>
#include <novatel_oem6_msgs/msg/ionutc.hpp>
#include <novatel_oem6_msgs/msg/mark2_time.hpp>
#include <novatel_oem6_msgs/msg/markpos.hpp>
#include <novatel_oem6_msgs/msg/marktime.hpp>
#include <novatel_oem6_msgs/msg/rangecmp.hpp>
#include <novatel_oem6_msgs/msg/rawephem.hpp>
#include <novatel_oem6_msgs/msg/rawimus.hpp>
#include <novatel_oem6_msgs/msg/rxstatus.hpp>
#include <novatel_oem6_msgs/srv/send_novatel_command.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/detail/nav_sat_fix__struct.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

#include "NtripForwarder.h"
#include "mrpt_sensorlib/mrpt_sensorlib.h"

namespace
{
const char* node_name = "mrpt_sensor_gnss_novatel";

const bool VERBOSE = mrpt::get_env<bool>("VERBOSE");

// INS status values from Novatel (see OEM6/OEM7 manual)
// These correspond to the ins_status field in INSPVAS messages
enum class InsStatus : uint32_t
{
  INS_INACTIVE = 0,
  INS_ALIGNING = 1,
  INS_HIGH_VARIANCE = 2,
  INS_SOLUTION_GOOD = 3,
  INS_SOLUTION_FREE = 6,
  INS_ALIGNMENT_COMPLETE = 7,
  INS_DETERMINING_ORIENTATION = 8,
  INS_WAITING_INITIALPOS = 9,
  INS_WAITING_AZIMUTH = 10,
  INS_INITIALIZING_BIASES = 11,
  INS_MOTION_DETECT = 12
};

const char* insStatusToString(InsStatus status)
{
  switch (status)
  {
    case InsStatus::INS_INACTIVE:
      return "INS_INACTIVE";
    case InsStatus::INS_ALIGNING:
      return "INS_ALIGNING";
    case InsStatus::INS_HIGH_VARIANCE:
      return "INS_HIGH_VARIANCE";
    case InsStatus::INS_SOLUTION_GOOD:
      return "INS_SOLUTION_GOOD";
    case InsStatus::INS_SOLUTION_FREE:
      return "INS_SOLUTION_FREE";
    case InsStatus::INS_ALIGNMENT_COMPLETE:
      return "INS_ALIGNMENT_COMPLETE";
    case InsStatus::INS_DETERMINING_ORIENTATION:
      return "INS_DETERMINING_ORIENTATION";
    case InsStatus::INS_WAITING_INITIALPOS:
      return "INS_WAITING_INITIALPOS";
    case InsStatus::INS_WAITING_AZIMUTH:
      return "INS_WAITING_AZIMUTH";
    case InsStatus::INS_INITIALIZING_BIASES:
      return "INS_INITIALIZING_BIASES";
    case InsStatus::INS_MOTION_DETECT:
      return "INS_MOTION_DETECT";
    default:
      return "UNKNOWN";
  }
}

// Structure to hold external IMU data
struct ExternalImuData
{
  double azimuth_deg = 0.0;  // Heading/yaw in degrees (0-360, CW from North)
  double azimuth_std_deg = 25.0;  // Standard deviation in degrees
  rclcpp::Time timestamp;
  bool valid = false;
};

// Rotation integrated from gyro samples [rad]. Only used to tell whether the
// vehicle turned between two instants (small angles, mostly about one axis).
struct GyroTurn
{
  double x = 0;
  double y = 0;
  double z = 0;
};

// Angle [deg] turned between two GyroTurn readings
double turnBetweenDeg(const GyroTurn& a, const GyroTurn& b)
{
  return mrpt::RAD2DEG(
      std::sqrt(mrpt::square(b.x - a.x) + mrpt::square(b.y - a.y) + mrpt::square(b.z - a.z)));
}

// Course over ground of a straight RTK fixed track, as the initial INS azimuth
struct GnssCourseTracker
{
  struct Point
  {
    double t = 0;  // [s] GNSS time
    double east = 0;  // [m] local plane around (ref_lat, ref_lon)
    double north = 0;
    GyroTurn turn;  // gyro rotation integrated up to this point
  };
  std::deque<Point> track;  // straight track, oldest first, points >= 0.1 m apart
  double ref_lat = 0;  // [deg]
  double ref_lon = 0;  // [deg]
  double last_t = 0;  // [s] GNSS time of the last RTK fixed epoch
  bool course_valid = false;  // the track is straight and long enough
  double course_deg = 0;  // azimuth of the track [deg, CW from North]
  double still_since = -1;  // [s] GNSS time since the antenna stands still, or -1
  Point still_ref;  // position where it started standing still
  bool waiting_logged = false;
  bool ready_logged = false;
  double ready_log_time = 0;  // [s, wall clock] of the last "course ready" log
  double last_fixed_time = 0;  // [s, wall clock] of the last RTK fixed epoch
  std::string last_discard;  // why the last straight track (>= 1 m) was discarded
  double last_discard_time = 0;  // [s, wall clock]

  // Gyro rotation, integrated continuously from the external IMU:
  GyroTurn gyro;
  double gyro_last_stamp = 0;  // [s] stamp of the last gyro sample, 0 if none
  double gyro_rx_time = 0;  // [s, wall clock] reception of the last gyro sample

  // Forward speed of the vehicle, from the optional odometry topic:
  double odom_speed = 0;  // [m/s]
  double odom_rx_time = 0;  // [s, wall clock] reception of the last odometry, 0 if none

  // Last azimuth sent, re-sent if the INS restarts its alignment while the
  // vehicle has neither moved nor turned since then:
  bool has_sent = false;
  double sent_course_deg = 0;
  double sent_lat = 0;  // [deg] antenna position when it was sent
  double sent_lon = 0;
  GyroTurn sent_turn;
  double sent_wall_time = 0;  // [s, wall clock]

  void reset()
  {
    track.clear();
    course_valid = false;
    still_since = -1;
    ready_logged = false;
  }
};

// Node state for managing INS alignment
struct NovatelNodeState
{
  std::mutex mutex;
  InsStatus last_ins_status = InsStatus::INS_INACTIVE;
  bool azimuth_sent = false;
  ExternalImuData external_imu;
  mrpt::hwdrivers::CGPSInterface* gps_interface = nullptr;

  // Parameters
  bool use_external_imu_azimuth = false;
  double external_imu_max_age_sec = 2.0;
  double external_imu_azimuth_deg_for_yaw_zero = 0.0;
  double manual_init_azimuth_deg = 0.0;
  double manual_init_azimuth_std_deg = 10.0;

  // Initial azimuth from the course of a straight forward drive with RTK fixed,
  // sent once the vehicle stops (for vehicles slower than the minimum kinematic
  // alignment velocity of SPAN, 1.15 m/s). It replaces the manual and the
  // external IMU azimuths. The external IMU gyros (if any) reject turns, and
  // the odometry (if any) rejects driving backward or turning in place:
  bool init_azimuth_from_gnss_course = false;
  double gnss_course_min_distance = 3.0;  // [m] straight track length
  double gnss_course_max_lateral = 0.03;  // [m] max distance of the track points to its line
  double gnss_course_azimuth_std_deg = 5.0;
  bool gnss_course_use_gyro = false;  // external IMU topic set
  bool gnss_course_use_odometry = false;  // odometry topic set
  GnssCourseTracker gnss_course;

  // Startup aiding, each sent once when the receiver still lacks it:
  bool approx_time_from_system_clock = false;
  std::string approx_position;  // "lat_deg lon_deg height_m", empty: disabled
  bool approx_time_sent = false;
  bool approx_position_sent = false;

  // Positions with no GNSS solution since startup (e.g. the INS propagating an
  // approximate position) are published as NO_FIX, unless this is true:
  bool ins_positions_before_gnss_fix = false;
  bool had_gnss_solution = false;

  // Use of the corrections by the receiver, from the latest BESTPOS:
  double bestpos_stamp = 0;  // [s, wall clock] 0 if none yet
  uint32_t position_type = 0;
  float diff_age = 0;
  std::string base_station_id;
};

// Convert quaternion to azimuth (heading) in degrees
// Azimuth for Novatel SPAN is:
// Left-handed rotation around z-axis in degrees clockwise from North.
// Assumes the IMU provides orientation in ENU frame with yaw=0 being North
// Output: azimuth in degrees, 0-360, clockwise from North
double quaternionToAzimuthDeg(
    const sensor_msgs::msg::Imu& imu_msg, double imu_azimuth_deg_for_yaw_zero)
{
  tf2::Quaternion q(
      imu_msg.orientation.x, imu_msg.orientation.y, imu_msg.orientation.z, imu_msg.orientation.w);

  tf2::Matrix3x3 m(q);
  double roll, pitch, yaw;
  m.getRPY(roll, pitch, yaw);

  // Convert from ENU yaw (rad, CCW from East) to azimuth (deg, CW from North)
  // ENU: yaw=0 is East, positive CCW
  // Azimuth: 0 is North, positive CW
  // Azimuth = imu_azimuth_deg_for_yaw_zero (e.g.90) - yaw_deg
  double yaw_deg = yaw * 180.0 / M_PI;
  double azimuth = imu_azimuth_deg_for_yaw_zero - yaw_deg;

  // Wrap to [0, 360)
  while (azimuth < 0.0)
  {
    azimuth += 360.0;
  }
  while (azimuth >= 360.0)
  {
    azimuth -= 360.0;
  }

  return azimuth;
}

// Novatel OEM6 time status (firmware reference, table 9): values below
// APPROXIMATE mean the receiver does not know the time yet.
constexpr uint8_t NV_TIME_STATUS_APPROXIMATE = 60;

// Whether a BESTPOS position type comes from a GNSS solution (not from a fixed
// or approximate position, nor from the INS alone):
bool isGnssPositionType(uint32_t position_type)
{
  using namespace mrpt::obs::gnss::nv_oem6_position_type;
  switch (position_type)
  {
    case NONE:
    case FIXEDPOS:
    case FIXEDHEIGHT:
    case DOPPLER_VELOCITY:
    case PROPAGATED:
    case INS:
      return false;
    default:
      return true;
  }
}

// "SETAPPROXTIME week seconds" for the current system clock (GPS time)
std::string approxTimeCommandNow()
{
  // GPS time = UTC + leap seconds (18 since 2017). An approximate time is all
  // the receiver needs, so this constant does not have to be updated often.
  constexpr double GPS_EPOCH_UNIX = 315964800.0;  // 1980-01-06T00:00:00Z
  constexpr double GPS_LEAP_SECONDS = 18.0;
  constexpr double SECONDS_PER_WEEK = 604800.0;

  const double gpsTime = mrpt::Clock::nowDouble() - GPS_EPOCH_UNIX + GPS_LEAP_SECONDS;
  const auto week = static_cast<int>(gpsTime / SECONDS_PER_WEEK);
  const double secondsInWeek = gpsTime - week * SECONDS_PER_WEEK;
  return mrpt::format("SETAPPROXTIME %d %.0f", week, secondsInWeek);
}

bool sendCommand(NovatelNodeState& state, const std::string& command, rclcpp::Logger& logger)
{
  if (!state.gps_interface)
  {
    RCLCPP_ERROR(logger, "GPS interface not available for sending commands");
    return false;
  }
  RCLCPP_INFO(logger, "Sending command: %s", command.c_str());
  const std::string cmd = command + "\r\n";
  return state.gps_interface->sendCustomCommand(cmd.c_str(), cmd.length());
}

// Sends the approximate time and position, once each, if the receiver lacks them
void sendStartupAiding(
    NovatelNodeState& state, const mrpt::obs::gnss::Message_NV_OEM6_BESTPOS& bestpos,
    rclcpp::Logger& logger)
{
  std::lock_guard<std::mutex> lock(state.mutex);

  if (state.approx_time_from_system_clock && !state.approx_time_sent &&
      bestpos.fields.header.time_status < NV_TIME_STATUS_APPROXIMATE)
  {
    state.approx_time_sent = sendCommand(state, approxTimeCommandNow(), logger);
  }

  if (!state.approx_position.empty() && !state.approx_position_sent &&
      bestpos.fields.position_type == mrpt::obs::gnss::nv_oem6_position_type::NONE)
  {
    state.approx_position_sent =
        sendCommand(state, "SETAPPROXPOS " + state.approx_position, logger);
  }
}

// Send SETINITAZIMUTH command to Novatel
bool sendAzimuthToNovatel(
    NovatelNodeState& state, double azimuth_deg, double std_deg, rclcpp::Logger& logger)
{
  if (!state.gps_interface)
  {
    RCLCPP_ERROR(logger, "GPS interface not available for sending commands");
    return false;
  }

  // Format: SETINITAZIMUTH azimuth stddev
  // azimuth in degrees (0-360, CW from North)
  // stddev in degrees (1 sigma)
  char cmd[128];
  snprintf(cmd, sizeof(cmd), "SETINITAZIMUTH %.6f %.6f\r\n", azimuth_deg, std_deg);

  RCLCPP_INFO(logger, "Sending azimuth command: SETINITAZIMUTH %.2f %.2f", azimuth_deg, std_deg);

  return state.gps_interface->sendCustomCommand(cmd, strlen(cmd));
}

// Check INS status and send azimuth if needed
void checkAndSendAzimuth(NovatelNodeState& state, rclcpp::Node& node, rclcpp::Logger& logger)
{
  std::lock_guard<std::mutex> lock(state.mutex);

  // Only send azimuth when INS is waiting for it or stuck in aligning
  if (state.last_ins_status != InsStatus::INS_WAITING_AZIMUTH &&
      state.last_ins_status != InsStatus::INS_ALIGNING)
  {
    return;
  }

  // With the GNSS course, the azimuth is sent from the BESTPOS updates:
  if (state.azimuth_sent || state.init_azimuth_from_gnss_course)
  {
    return;
  }

  double azimuth_deg = state.manual_init_azimuth_deg;
  double azimuth_std_deg = state.manual_init_azimuth_std_deg;

  // Prefer external IMU if enabled and data is fresh
  if (state.use_external_imu_azimuth && state.external_imu.valid)
  {
    double age = (node.get_clock()->now() - state.external_imu.timestamp).seconds();

    if (age <= state.external_imu_max_age_sec)
    {
      azimuth_deg = state.external_imu.azimuth_deg;
      azimuth_std_deg = state.external_imu.azimuth_std_deg;

      RCLCPP_INFO(
          logger,
          "Using external IMU azimuth: %.2f deg (std: %.2f deg, age: "
          "%.2f s)",
          azimuth_deg, azimuth_std_deg, age);
    }
    else
    {
      RCLCPP_WARN(
          logger,
          "External IMU data too old (%.2f s > %.2f s), using manual "
          "azimuth: %.2f deg",
          age, state.external_imu_max_age_sec, azimuth_deg);
    }
  }

  if (sendAzimuthToNovatel(state, azimuth_deg, azimuth_std_deg, logger))
  {
    state.azimuth_sent = true;
    RCLCPP_INFO(
        logger, "Azimuth command sent: %.2f deg (std: %.2f deg)", azimuth_deg, azimuth_std_deg);
  }
  else
  {
    RCLCPP_ERROR(logger, "Failed to send azimuth command");
  }
}

// Largest distance of the track points to the line through its end points [m]
double maxLateralDeviation(const std::deque<GnssCourseTracker::Point>& track)
{
  const auto& a = track.front();
  const auto& b = track.back();
  const double de = b.east - a.east;
  const double dn = b.north - a.north;
  const double len = std::hypot(de, dn);
  if (len < 1e-6)
  {
    return 0.0;
  }
  double max_dev = 0.0;
  for (const auto& p : track)
  {
    const double dev = std::abs((p.east - a.east) * dn - (p.north - a.north) * de) / len;
    max_dev = std::max(max_dev, dev);
  }
  return max_dev;
}

// Position [m] of (lat, lon) in a local east/north plane around (lat0, lon0)
// [deg]: accurate enough within a few hundred meters.
void localEastNorth(double lat0, double lon0, double lat, double lon, double& east, double& north)
{
  constexpr double EARTH_RADIUS = 6378137.0;  // [m]
  east = mrpt::DEG2RAD(lon - lon0) * EARTH_RADIUS * std::cos(mrpt::DEG2RAD(lat0));
  north = mrpt::DEG2RAD(lat - lat0) * EARTH_RADIUS;
}

double trackLength(const std::deque<GnssCourseTracker::Point>& track)
{
  return std::hypot(
      track.back().east - track.front().east, track.back().north - track.front().north);
}

// While the INS waits for its azimuth: tracks the RTK fixed positions and, once
// a straight forward track is long enough and the vehicle then stands still for
// 1 s, sends its course as the initial azimuth. The track keeps only the newest
// points that are on a straight line, with the vehicle heading unchanged since
// them (external IMU gyros) and driving forward (odometry). The vehicle must
// keep still (no turning) during the coarse alignment that follows (~30 s).
void updateGnssCourse(
    NovatelNodeState& state, const mrpt::obs::gnss::Message_NV_OEM6_BESTPOS& bestpos,
    rclcpp::Logger& logger)
{
  using namespace mrpt::obs::gnss;

  constexpr double MIN_POINT_SPACING = 0.10;  // [m] between track points
  constexpr double MAX_TRACK_LENGTH = 30.0;  // [m]
  constexpr double STILL_RADIUS = 0.05;  // [m] of the antenna, around where it stopped
  constexpr double MAX_STILL_SPEED = 0.02;  // [m/s] from odometry
  constexpr double STILL_TIME = 1.0;  // [s]
  constexpr double MAX_STOP_DELAY = 2.0;  // [s] from the last track point to the stop
  constexpr double MAX_GAP = 0.5;  // [s] between RTK fixed epochs
  constexpr double MAX_TURN_DEG = 2.0;  // vehicle rotation since the track start
  constexpr double MAX_STILL_TURN_DEG = 0.5;  // vehicle rotation while standing still
  constexpr double MIN_FORWARD_SPEED = 0.05;  // [m/s] from odometry
  constexpr double MAX_SENSOR_AGE = 0.5;  // [s] of the gyro and odometry data
  constexpr double ALIGNMENT_RETRY_TIME = 120.0;  // [s] still aligning after the azimuth

  std::lock_guard<std::mutex> lock(state.mutex);
  auto& c = state.gnss_course;

  if (!state.init_azimuth_from_gnss_course)
  {
    return;
  }
  if (state.last_ins_status != InsStatus::INS_ALIGNING &&
      state.last_ins_status != InsStatus::INS_WAITING_AZIMUTH)
  {
    c.reset();
    return;
  }
  const double now = mrpt::Clock::nowDouble();
  if (state.azimuth_sent)
  {
    if (now - c.sent_wall_time < ALIGNMENT_RETRY_TIME)
    {
      return;
    }
    RCLCPP_WARN(
        logger, "INS still aligning %.0f s after its azimuth: a new one will be sent",
        ALIGNMENT_RETRY_TIME);
    state.azimuth_sent = false;
  }

  const auto type = bestpos.fields.position_type;
  const bool rtk_fixed =
      bestpos.fields.solution_stat == nv_oem6_solution_status::SOL_COMPUTED &&
      (type == nv_oem6_position_type::NARROW_INT || type == nv_oem6_position_type::WIDE_INT ||
       type == nv_oem6_position_type::L1_INT);
  if (!rtk_fixed)
  {
    return;  // a long enough gap of RTK fixed epochs resets the track below
  }
  // Discards the track, keeping the reason (for diagnostics) if it was >= 1 m:
  const auto discard = [&c, now](const char* reason)
  {
    if (c.track.size() > 1 && trackLength(c.track) >= 1.0)
    {
      c.last_discard = reason;
      c.last_discard_time = now;
    }
    c.reset();
  };

  const double t = bestpos.fields.header.week * 604800.0 + bestpos.fields.header.ms_in_week * 1e-3;
  if (!c.track.empty() && t - c.last_t > MAX_GAP)
  {
    discard("RTK fixed lost");
  }
  c.last_t = t;
  c.last_fixed_time = now;

  const bool gyro_ok = !state.gnss_course_use_gyro || now - c.gyro_rx_time < MAX_SENSOR_AGE;
  const bool odom_ok = !state.gnss_course_use_odometry || now - c.odom_rx_time < MAX_SENSOR_AGE;

  // The INS restarted its alignment: re-send the last azimuth if the vehicle has
  // neither moved nor turned since it was sent.
  if (c.has_sent)
  {
    double de = 0;
    double dn = 0;
    localEastNorth(c.sent_lat, c.sent_lon, bestpos.fields.lat, bestpos.fields.lon, de, dn);
    if (gyro_ok && std::hypot(de, dn) <= STILL_RADIUS &&
        turnBetweenDeg(c.sent_turn, c.gyro) <= MAX_TURN_DEG)
    {
      RCLCPP_INFO(logger, "Re-sending the GNSS course azimuth: %.2f deg", c.sent_course_deg);
      if (sendAzimuthToNovatel(state, c.sent_course_deg, state.gnss_course_azimuth_std_deg, logger))
      {
        state.azimuth_sent = true;
        c.sent_wall_time = now;
      }
      return;
    }
    c.has_sent = false;
  }

  if (!c.waiting_logged)
  {
    RCLCPP_INFO(
        logger,
        "INS waiting for its azimuth: drive forward in a straight line for %.1f m with RTK "
        "fixed, then stop and keep still (no turning) for ~30 s",
        state.gnss_course_min_distance);
    c.waiting_logged = true;
  }
  if (!gyro_ok || !odom_ok)
  {
    static rclcpp::Clock throttle_clock;
    RCLCPP_WARN_THROTTLE(
        logger, throttle_clock, 10000, "GNSS course: no recent %s data, track discarded",
        gyro_ok ? "odometry" : "external IMU");
    discard(gyro_ok ? "no odometry data" : "no external IMU data");
    return;
  }

  if (c.track.empty())
  {
    c.ref_lat = bestpos.fields.lat;
    c.ref_lon = bestpos.fields.lon;
  }
  GnssCourseTracker::Point p;
  p.t = t;
  p.turn = c.gyro;
  localEastNorth(c.ref_lat, c.ref_lon, bestpos.fields.lat, bestpos.fields.lon, p.east, p.north);

  const bool moved =
      c.track.empty() ||
      std::hypot(p.east - c.track.back().east, p.north - c.track.back().north) >= MIN_POINT_SPACING;
  if (moved)
  {
    if (state.gnss_course_use_odometry && c.odom_speed < MIN_FORWARD_SPEED)
    {
      discard("not driving forward");  // backward, or turning in place
      return;
    }
    c.track.push_back(p);
    c.still_since = -1;
  }
  else if (
      c.still_since < 0 ||
      (state.gnss_course_use_odometry && std::abs(c.odom_speed) > MAX_STILL_SPEED) ||
      turnBetweenDeg(c.still_ref.turn, c.gyro) > MAX_STILL_TURN_DEG ||
      std::hypot(p.east - c.still_ref.east, p.north - c.still_ref.north) > STILL_RADIUS)
  {
    c.still_since = t;
    c.still_ref = p;
  }

  // Keep only the newest straight part, with no turn since its first point:
  const bool was_valid = c.course_valid;
  bool turned = false;
  while (c.track.size() > 1)
  {
    if (turnBetweenDeg(c.track.front().turn, c.gyro) > MAX_TURN_DEG)
    {
      turned = true;
    }
    else if (
        maxLateralDeviation(c.track) <= state.gnss_course_max_lateral &&
        trackLength(c.track) <= MAX_TRACK_LENGTH)
    {
      break;
    }
    c.track.pop_front();
  }
  c.course_valid = c.track.size() > 1 && trackLength(c.track) >= state.gnss_course_min_distance;
  if (!c.course_valid)
  {
    if (was_valid)
    {
      c.last_discard = turned ? "turned" : "path not straight";
      c.last_discard_time = now;
    }
    c.ready_logged = false;
    return;
  }
  const double de = c.track.back().east - c.track.front().east;
  const double dn = c.track.back().north - c.track.front().north;
  c.course_deg = mrpt::RAD2DEG(std::atan2(de, dn));
  if (c.course_deg < 0)
  {
    c.course_deg += 360.0;
  }
  if (!c.ready_logged && now - c.ready_log_time > 10.0)
  {
    RCLCPP_INFO(
        logger, "GNSS course ready (%.1f m straight track, %.1f deg): stop and keep still",
        trackLength(c.track), c.course_deg);
    c.ready_log_time = now;
  }
  c.ready_logged = true;

  // Send once stopped for STILL_TIME, right after the track:
  if (c.still_since < 0 || t - c.still_since < STILL_TIME)
  {
    return;
  }
  if (c.still_since - c.track.back().t > MAX_STOP_DELAY)
  {
    RCLCPP_INFO(logger, "GNSS course: the stop came too late after the track, drive again");
    discard("stopped too late");
    return;
  }

  RCLCPP_INFO(
      logger, "GNSS course of the last %.1f m straight track: %.2f deg", trackLength(c.track),
      c.course_deg);
  if (!sendAzimuthToNovatel(state, c.course_deg, state.gnss_course_azimuth_std_deg, logger))
  {
    RCLCPP_ERROR(logger, "Failed to send azimuth command");
    return;  // retried on the next epoch
  }
  state.azimuth_sent = true;
  c.waiting_logged = false;
  c.has_sent = true;
  c.sent_course_deg = c.course_deg;
  c.sent_lat = bestpos.fields.lat;
  c.sent_lon = bestpos.fields.lon;
  c.sent_turn = c.gyro;
  c.sent_wall_time = now;
  RCLCPP_INFO(logger, "Keep the vehicle still (no turning) during the INS coarse alignment");
  c.reset();
}

struct NovatelPublishers
{
  rclcpp::Publisher<novatel_oem6_msgs::msg::BESTPOS>::SharedPtr bestpos;
  rclcpp::Publisher<novatel_oem6_msgs::msg::INSPVAS>::SharedPtr inspvas;
  rclcpp::Publisher<novatel_oem6_msgs::msg::INSCOVS>::SharedPtr inscovs;
  rclcpp::Publisher<novatel_oem6_msgs::msg::RAWIMUS>::SharedPtr rawimus;
  rclcpp::Publisher<novatel_oem6_msgs::msg::MARKPOS>::SharedPtr markpos;
  rclcpp::Publisher<novatel_oem6_msgs::msg::MARKTIME>::SharedPtr marktime;
  rclcpp::Publisher<novatel_oem6_msgs::msg::MARK2TIME>::SharedPtr mark2time;
  rclcpp::Publisher<novatel_oem6_msgs::msg::IONUTC>::SharedPtr ionutc;
  rclcpp::Publisher<novatel_oem6_msgs::msg::RAWEPHEM>::SharedPtr rawephem;
  rclcpp::Publisher<novatel_oem6_msgs::msg::RANGECMP>::SharedPtr rangecmp;
  rclcpp::Publisher<novatel_oem6_msgs::msg::RXSTATUS>::SharedPtr rxstatus;
};

// Fixed-size char fields (e.g. base station ID) are padded with NULs, which
// are not valid inside a ROS string: keep only up to the first NUL.
std::string fixedCharsToString(const char* s, size_t maxLen)
{
  return std::string(s, strnlen(s, maxLen));
}

template <typename T>
void ensurePublisher(
    typename rclcpp::Publisher<T>::SharedPtr& pub, rclcpp::Node* node, const std::string& topic)
{
  if (!pub)
  {
    pub = node->create_publisher<T>(topic, rclcpp::SensorDataQoS());
  }
}

// ============================================================================
// CONVERSION FUNCTIONS (add to anonymous namespace)
// ============================================================================

novatel_oem6_msgs::msg::BESTPOS convertBESTPOS(
    const mrpt::obs::gnss::Message_NV_OEM6_BESTPOS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::BESTPOS out;
  out.header = header;

  out.solution_stat = msg.fields.solution_stat;
  out.position_type = msg.fields.position_type;
  out.lat = msg.fields.lat;
  out.lon = msg.fields.lon;
  out.hgt = msg.fields.hgt;
  out.undulation = msg.fields.undulation;
  out.datum_id = msg.fields.datum_id;
  out.lat_sigma = msg.fields.lat_sigma;
  out.lon_sigma = msg.fields.lon_sigma;
  out.hgt_sigma = msg.fields.hgt_sigma;
  out.base_station_id = fixedCharsToString(msg.fields.base_station_id, 4);
  out.diff_age = msg.fields.diff_age;
  out.sol_age = msg.fields.sol_age;
  out.num_sats_tracked = msg.fields.num_sats_tracked;
  out.num_sats_sol = msg.fields.num_sats_sol;
  out.num_sats_sol_l1 = msg.fields.num_sats_sol_L1;
  out.num_sats_sol_multi = msg.fields.num_sats_sol_multi;
  out.reserved = msg.fields.reserved;
  out.ext_sol_stat = msg.fields.ext_sol_stat;
  out.galileo_beidou_mask = msg.fields.galileo_beidou_mask;
  out.gps_glonass_mask = msg.fields.gps_glonass_mask;

  return out;
}

novatel_oem6_msgs::msg::INSPVAS convertINSPVAS(
    const mrpt::obs::gnss::Message_NV_OEM6_INSPVAS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::INSPVAS out;
  out.header = header;

  out.week = msg.fields.week;
  out.seconds_in_week = msg.fields.seconds_in_week;
  out.lat = msg.fields.lat;
  out.lon = msg.fields.lon;
  out.hgt = msg.fields.hgt;
  out.vel_north = msg.fields.vel_north;
  out.vel_east = msg.fields.vel_east;
  out.vel_up = msg.fields.vel_up;
  out.roll = msg.fields.roll;
  out.pitch = msg.fields.pitch;
  out.azimuth = msg.fields.azimuth;
  out.ins_status = msg.fields.ins_status;

  return out;
}

novatel_oem6_msgs::msg::INSCOVS convertINSCOVS(
    const mrpt::obs::gnss::Message_NV_OEM6_INSCOVS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::INSCOVS out;
  out.header = header;

  out.week = msg.fields.week;
  out.seconds_in_week = msg.fields.seconds_in_week;

  for (int i = 0; i < 9; i++)
  {
    out.pos_cov[i] = msg.fields.pos_cov[i];
    out.att_cov[i] = msg.fields.att_cov[i];
    out.vel_cov[i] = msg.fields.vel_cov[i];
  }

  return out;
}

novatel_oem6_msgs::msg::RAWIMUS convertRAWIMUS(
    const mrpt::obs::gnss::Message_NV_OEM6_RAWIMUS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::RAWIMUS out;
  out.header = header;

  out.week = msg.fields.week;
  out.week_seconds = msg.fields.week_seconds;
  out.imu_status = msg.fields.imu_status;
  out.accel_z = msg.fields.accel_z;
  out.accel_y_neg = msg.fields.accel_y_neg;
  out.accel_x = msg.fields.accel_x;
  out.gyro_z = msg.fields.gyro_z;
  out.gyro_y_neg = msg.fields.gyro_y_neg;
  out.gyro_x = msg.fields.gyro_x;

  return out;
}

novatel_oem6_msgs::msg::MARKPOS convertMARKPOS(
    const mrpt::obs::gnss::Message_NV_OEM6_MARKPOS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::MARKPOS out;
  out.header = header;

  out.solution_stat = msg.fields.solution_stat;
  out.position_type = msg.fields.position_type;
  out.lat = msg.fields.lat;
  out.lon = msg.fields.lon;
  out.hgt = msg.fields.hgt;
  out.undulation = msg.fields.undulation;
  out.datum_id = msg.fields.datum_id;
  out.lat_sigma = msg.fields.lat_sigma;
  out.lon_sigma = msg.fields.lon_sigma;
  out.hgt_sigma = msg.fields.hgt_sigma;
  out.base_station_id = fixedCharsToString(msg.fields.base_station_id, 4);
  out.diff_age = msg.fields.diff_age;
  out.sol_age = msg.fields.sol_age;
  out.num_sats_tracked = msg.fields.num_sats_tracked;
  out.num_sats_sol = msg.fields.num_sats_sol;
  out.num_sats_sol_l1 = msg.fields.num_sats_sol_L1;
  out.num_sats_sol_multi = msg.fields.num_sats_sol_multi;
  out.reserved = msg.fields.reserved;
  out.ext_sol_stat = msg.fields.ext_sol_stat;
  out.galileo_beidou_mask = msg.fields.galileo_beidou_mask;
  out.gps_glonass_mask = msg.fields.gps_glonass_mask;

  return out;
}

novatel_oem6_msgs::msg::MARKTIME convertMARKTIME(
    const mrpt::obs::gnss::Message_NV_OEM6_MARKTIME& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::MARKTIME out;
  out.header = header;

  out.week = msg.fields.week;
  out.week_seconds = msg.fields.week_seconds;
  out.clock_offset = msg.fields.clock_offset;
  out.clock_offset_std = msg.fields.clock_offset_std;
  out.utc_offset = msg.fields.utc_offset;
  out.clock_status = msg.fields.clock_status;

  return out;
}

novatel_oem6_msgs::msg::MARK2TIME convertMARK2TIME(
    const mrpt::obs::gnss::Message_NV_OEM6_MARK2TIME& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::MARK2TIME out;
  out.header = header;

  out.week = msg.fields.week;
  out.week_seconds = msg.fields.week_seconds;
  out.clock_offset = msg.fields.clock_offset;
  out.clock_offset_std = msg.fields.clock_offset_std;
  out.utc_offset = msg.fields.utc_offset;
  out.clock_status = msg.fields.clock_status;

  return out;
}

novatel_oem6_msgs::msg::IONUTC convertIONUTC(
    const mrpt::obs::gnss::Message_NV_OEM6_IONUTC& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::IONUTC out;
  out.header = header;

  out.a0 = msg.fields.a0;
  out.a1 = msg.fields.a1;
  out.a2 = msg.fields.a2;
  out.a3 = msg.fields.a3;
  out.b0 = msg.fields.b0;
  out.b1 = msg.fields.b1;
  out.b2 = msg.fields.b2;
  out.b3 = msg.fields.b3;
  out.utc_wn = msg.fields.utc_wn;
  out.tot = msg.fields.tot;
  out.a0_utc = msg.fields.A0;
  out.a1_utc = msg.fields.A1;
  out.wn_lsf = msg.fields.wn_lsf;
  out.dn = msg.fields.dn;
  out.deltat_ls = msg.fields.deltat_ls;
  out.deltat_lsf = msg.fields.deltat_lsf;
  out.reserved = msg.fields.reserved;

  return out;
}

novatel_oem6_msgs::msg::RAWEPHEM convertRAWEPHEM(
    const mrpt::obs::gnss::Message_NV_OEM6_RAWEPHEM& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::RAWEPHEM out;
  out.header = header;

  out.sat_prn = msg.fields.sat_prn;
  out.ref_week = msg.fields.ref_week;
  out.ref_secs = msg.fields.ref_secs;

  std::copy(
      std::begin(msg.fields.subframe1), std::end(msg.fields.subframe1), out.subframe1.begin());
  std::copy(
      std::begin(msg.fields.subframe2), std::end(msg.fields.subframe2), out.subframe2.begin());
  std::copy(
      std::begin(msg.fields.subframe3), std::end(msg.fields.subframe3), out.subframe3.begin());

  return out;
}

// Reads n bytes (n <= 8) as a little-endian unsigned integer.
uint64_t readLittleEndian(const uint8_t* p, size_t n)
{
  uint64_t v = 0;
  for (size_t i = 0; i < n; i++)
  {
    v |= static_cast<uint64_t>(p[i]) << (8 * i);
  }
  return v;
}

// Sign-extends the lowest `bits` bits of `v`.
int64_t signExtend(uint64_t v, unsigned int bits)
{
  const uint64_t m = uint64_t(1) << (bits - 1);
  v &= (uint64_t(1) << bits) - 1;
  return static_cast<int64_t>((v ^ m) - m);
}

novatel_oem6_msgs::msg::RANGECMP convertRANGECMP(
    const mrpt::obs::gnss::Message_NV_OEM6_RANGECMP& msg, const std_msgs::msg::Header& header)
{
  // Pseudorange standard deviation [m] for each 4-bit code
  constexpr float psrStdTable[16] = {0.050f, 0.075f, 0.113f, 0.169f, 0.253f, 0.380f,
                                     0.570f, 0.854f, 1.281f, 2.375f, 4.750f, 9.500f,
                                     19.0f,  38.0f,  76.0f,  152.0f};

  novatel_oem6_msgs::msg::RANGECMP out;
  out.header = header;
  out.obs.reserve(msg.obs_data.size());

  for (const auto& rec : msg.obs_data)
  {
    const uint8_t* d = rec.data;
    const auto status = static_cast<uint32_t>(readLittleEndian(d, 4));
    const uint64_t dopPsr = readLittleEndian(d + 4, 8);
    const uint64_t lockCno = readLittleEndian(d + 18, 6);

    novatel_oem6_msgs::msg::RangeObs o;
    o.tracking_status = status;
    o.phase_locked = (status & (1u << 10)) != 0;
    o.code_locked = (status & (1u << 12)) != 0;
    o.system = static_cast<uint8_t>((status >> 16) & 0x07);
    o.signal_type = static_cast<uint8_t>((status >> 21) & 0x1F);
    o.doppler = static_cast<double>(signExtend(dopPsr, 28)) / 256.0;
    o.pseudorange = static_cast<double>(dopPsr >> 28) / 128.0;
    o.pseudorange_std = psrStdTable[d[16] & 0x0F];
    o.prn = d[17];
    o.lock_time = static_cast<float>(lockCno & 0x1FFFFF) / 32.0f;
    o.cno = 20.0f + static_cast<float>((lockCno >> 21) & 0x1F);
    o.glonass_freq = static_cast<uint8_t>((lockCno >> 26) & 0x3F);
    out.obs.push_back(o);
  }

  return out;
}

novatel_oem6_msgs::msg::RXSTATUS convertRXSTATUS(
    const mrpt::obs::gnss::Message_NV_OEM6_RXSTATUS& msg, const std_msgs::msg::Header& header)
{
  novatel_oem6_msgs::msg::RXSTATUS out;
  out.header = header;

  out.error = msg.fields.error;
  out.num_stats = msg.fields.num_stats;
  out.rxstat = msg.fields.rxstat;
  out.rxstat_pri = msg.fields.rxstat_pri;
  out.rxstat_set = msg.fields.rxstat_set;
  out.rxstat_clear = msg.fields.rxstat_clear;
  out.aux1stat = msg.fields.aux1stat;
  out.aux1stat_pri = msg.fields.aux1stat_pri;
  out.aux1stat_set = msg.fields.aux1stat_set;
  out.aux1stat_clear = msg.fields.aux1stat_clear;
  out.aux2stat = msg.fields.aux2stat;
  out.aux2stat_pri = msg.fields.aux2stat_pri;
  out.aux2stat_set = msg.fields.aux2stat_set;
  out.aux2stat_clear = msg.fields.aux2stat_clear;
  out.aux3stat = msg.fields.aux3stat;
  out.aux3stat_pri = msg.fields.aux3stat_pri;
  out.aux3stat_set = msg.fields.aux3stat_set;
  out.aux3stat_clear = msg.fields.aux3stat_clear;

  return out;
}

void ntripDiagnostics(
    diagnostic_updater::DiagnosticStatusWrapper& stat, const mrpt_sensors::NtripForwarder& fwd,
    NovatelNodeState& state)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  const auto st = fwd.status();
  const auto& p = fwd.parameters();
  const double now = mrpt::Clock::nowDouble();
  const bool gotData = st.connected && st.last_data_stamp >= st.connected_since;
  const double lastData = gotData ? st.last_data_stamp : st.connected_since;

  if (!st.connected)
  {
    if (st.caster_error.empty())
    {
      stat.summary(DiagnosticStatus::WARN, "Connecting to the NTRIP caster...");
    }
    else
    {
      stat.summaryf(
          DiagnosticStatus::ERROR, "Not connected to the NTRIP caster: %s",
          st.caster_error.c_str());
    }
  }
  else if (!st.serial_open)
  {
    stat.summaryf(
        DiagnosticStatus::ERROR, "Corrections not forwarded to the receiver: %s",
        st.serial_error.c_str());
  }
  else if (now - lastData > 0.5 * p.stream_timeout)
  {
    stat.summaryf(DiagnosticStatus::WARN, "No corrections for %.1f s", now - lastData);
  }
  else
  {
    stat.summaryf(DiagnosticStatus::OK, "Receiving corrections (%.0f B/s)", st.data_rate);
  }

  stat.add("Caster", mrpt::format("%s:%i", p.caster.server.c_str(), p.caster.port));
  stat.add("Mount point", p.caster.mountpoint);
  stat.add("Serial port", p.serial_port);
  stat.add("Connected", st.connected);
  stat.add("Serial port open", st.serial_open);
  stat.add("Seconds since last data", st.last_data_stamp > 0 ? now - st.last_data_stamp : -1.0);
  stat.add("Data rate (B/s)", st.data_rate);
  stat.add("Bytes received", st.bytes_received);
  stat.add("Bytes forwarded", st.bytes_forwarded);
  stat.add("GGA sent to caster", st.gga_sent);
  stat.add("Connections", st.connections);
  stat.add("Last caster error", st.caster_error);
  stat.add("Last serial port error", st.serial_error);

  std::lock_guard<std::mutex> lock(state.mutex);
  stat.add(
      "Seconds since last BESTPOS", state.bestpos_stamp > 0 ? now - state.bestpos_stamp : -1.0);
  stat.add("Receiver position type", state.position_type);
  stat.add("Receiver correction age (s)", state.diff_age);
  stat.add("Receiver base station ID", state.base_station_id);
}

// Progress of the initial INS azimuth from the GNSS course, as the next thing
// the operator must do. "Step" is one of: waiting_ins, waiting_rtk, drive, stop,
// keep_still, aligned.
void gnssCourseDiagnostics(
    diagnostic_updater::DiagnosticStatusWrapper& stat, NovatelNodeState& state)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  std::lock_guard<std::mutex> lock(state.mutex);
  const auto& c = state.gnss_course;
  const double now = mrpt::Clock::nowDouble();
  const double length = c.track.size() > 1 ? trackLength(c.track) : 0.0;
  const auto ins = state.last_ins_status;
  const bool aligning = ins == InsStatus::INS_ALIGNING || ins == InsStatus::INS_WAITING_AZIMUTH;
  const bool aligned = ins == InsStatus::INS_ALIGNMENT_COMPLETE ||
                       ins == InsStatus::INS_SOLUTION_GOOD || ins == InsStatus::INS_HIGH_VARIANCE ||
                       ins == InsStatus::INS_SOLUTION_FREE;

  std::string step;
  if (aligned)
  {
    step = "aligned";
    if (c.has_sent)
    {
      stat.summaryf(
          DiagnosticStatus::OK, "INS aligned (azimuth %.1f deg from the GNSS course)",
          c.sent_course_deg);
    }
    else
    {
      stat.summary(DiagnosticStatus::OK, "INS aligned");
    }
  }
  else if (!aligning)
  {
    step = "waiting_ins";
    stat.summaryf(
        DiagnosticStatus::OK, "Waiting for the INS to start aligning (%s)", insStatusToString(ins));
  }
  else if (state.azimuth_sent)
  {
    step = "keep_still";
    stat.summaryf(
        DiagnosticStatus::WARN, "Azimuth %.1f deg sent %.0f s ago: keep still, no turning",
        c.sent_course_deg, now - c.sent_wall_time);
  }
  else if (now - c.last_fixed_time > 1.0)
  {
    step = "waiting_rtk";
    stat.summary(DiagnosticStatus::WARN, "Waiting for RTK fixed to take the course");
  }
  else if (!c.course_valid)
  {
    step = "drive";
    stat.summaryf(
        DiagnosticStatus::WARN, "Drive forward in a straight line: %.1f of %.1f m", length,
        state.gnss_course_min_distance);
  }
  else
  {
    step = "stop";
    stat.summaryf(
        DiagnosticStatus::WARN, "Course ready (%.1f deg): stop and keep still", c.course_deg);
  }

  stat.add("Step", step);
  stat.add("INS status", insStatusToString(ins));
  stat.add("Track length (m)", length);
  stat.add("Required length (m)", state.gnss_course_min_distance);
  stat.add("Course (deg)", c.course_valid ? c.course_deg : -1.0);
  stat.add("Sent azimuth (deg)", c.has_sent ? c.sent_course_deg : -1.0);
  stat.add("Seconds since sent", c.has_sent ? now - c.sent_wall_time : -1.0);
  stat.add("Last discard", c.last_discard);
  stat.add("Seconds since last discard", c.last_discard.empty() ? -1.0 : now - c.last_discard_time);
  stat.add("Gyro check", state.gnss_course_use_gyro);
  stat.add("Odometry check", state.gnss_course_use_odometry);
}

}  // anonymous namespace

// Updated sensor configuration with improved INS initialization sequence
// Key changes from original:
// 1. Added INSCOMMAND ENABLE to actually start the INS
// 2. Removed static SETINITAZIMUTH from config (sent dynamically based on INS
// state)
// 3. Added elevation cutoff to reduce multipath
// 4. Changed default baud rate to 115200 (typical for USB)
// 5. Added INSATT log for attitude monitoring
// 6. Added RXSTATUS for diagnostics
const char* sensorConfig = R""""(
# Configuration INI file block for mrpt-hwdrivers sensor.
# Read more online:
# https://www.mrpt.org/list-of-mrpt-apps/application-rawlog-grabber/
#

# =======================================================
#  SENSOR: GPS
# =======================================================
[GPS]
driver          = CGPSInterface
process_rate    = ${PROCESS_RATE}  // Hz

sensorLabel     = NOVATEL

# Serial port configuration:
COM_port_LIN = ${NOVATEL_SERIAL_PORT}
baudRate     = ${SERIAL_BAUD_RATE}

# Parser for GNSS data - AUTO will detect NMEA and Novatel binary
parser = AUTO

# Raw data dump (optional, for debugging)
raw_dump_file_prefix = ${RAW_DUMP_FILE}

# Sensor pose (antenna phase center relative to vehicle frame)
pose_x = ${SENSOR_POSE_X}
pose_y = ${SENSOR_POSE_Y}
pose_z = ${SENSOR_POSE_Z}

# Setup commands configuration
custom_cmds_delay = 0.2
custom_cmds_append_CRLF = true

# === INITIALIZATION SEQUENCE ===
# Order matters! Configure before enabling INS.

# 1. Clear all existing logs
setup_cmd1 = UNLOGALL

# 2. PPS output for external sensor synchronization
setup_cmd2 = PPSCONTROL ENABLE POSITIVE 1.0 25000

# 3. NMEA output on COM2 for LiDAR sync (if needed)
setup_cmd3 = serialconfig COM2 9600
setup_cmd4 = LOG COM2 GPRMC ONTIME 1

# 4. Configure NTRIP/RTK correction input port
setup_cmd5 = interfacemode USB3 RTCMV3 none off
setup_cmd6 = LOG USB3 GPGGA ONTIME 1

# 5. Satellite elevation cutoff (degrees) - reduces multipath
setup_cmd7 = ECUTOFF 10

# 6. Enable SBAS corrections
setup_cmd8 = sbascontrol enable auto

# === IMU/INS LEVER ARM CONFIGURATION ===
# CRITICAL: These must be measured accurately for good INS performance

# 7. IMU orientation (defines how IMU is mounted)
# See Novatel manual Table 9 for orientation codes:
#   1: Z up, Y forward    5: Z up, Z forward
#   2: Z up, X forward    6: Z down, Y forward (common vehicle setup)
#   3: Z down, Y forward  7: Z down, X forward
#   4: Z down, X forward  etc.
setup_cmd9 = SETIMUORIENTATION ${SETIMUORIENTATION}

# 8. Vehicle body rotation (rotation from IMU frame to vehicle frame)
# Format: roll pitch azimuth roll_std pitch_std azimuth_std (degrees)
setup_cmd10 = VEHICLEBODYROTATION ${VEHICLEBODYROTATION}
setup_cmd11 = APPLYVEHICLEBODYROTATION enable

# 9. IMU to antenna offset (in IMU frame)
# Format: x y z x_std y_std z_std (meters)
# CRITICAL for RTK+INS fusion accuracy
setup_cmd12 = SETIMUTOANTOFFSET ${SETIMUTOANTOFFSET}

# 10. INS solution output offset from IMU center
# Format: x y z (meters, in vehicle frame)
setup_cmd13 = SETINSOFFSET ${SETINSOFFSET}

# === INS ALIGNMENT CONFIGURATION ===

# 11. Alignment mode - determines how heading is initialized
# Options:
#   UNAIDED     - Stationary alignment, requires SETINITAZIMUTH command
#   KINEMATIC   - Requires motion to determine heading (needs ~20km/h)
#   AUTOMATIC   - Receiver decides based on available aiding
#   AIDED_TRANSFER - Use heading from external source
#   STATIC      - High-accuracy stationary alignment (longer time)
setup_cmd14 = ALIGNMENTMODE ${ALIGNMENT_MODE}

# 12. Enable the INS engine - REQUIRED to start INS processing!
setup_cmd15 = INSCOMMAND ENABLE

# === OUTPUT LOG CONFIGURATION ===

# Only logs with a dedicated MRPT parser: others (e.g. BESTVELB, INSATTB) go
# through the generic frame container, whose decoding is currently broken.

# 13. Position logs (high rate for navigation)
setup_cmd16 = LOG USB1 BESTPOSB ONTIME 0.05

# 14. INS solution (position + velocity + attitude)
setup_cmd17 = LOG USB1 INSPVASB ONTIME 0.05

# 15. Raw measurements for post-processing and RTK
setup_cmd18 = LOG USB1 RANGECMPB ONTIME 1
setup_cmd19 = LOG USB1 RAWEPHEMB ONCHANGED
setup_cmd20 = LOG USB1 IONUTCB ONCHANGED

# 16. Diagnostics and status
setup_cmd21 = LOG USB1 VERSION ONCE
setup_cmd22 = LOG USB1 RXSTATUSB ONTIME 10

# 17. GGA for NTRIP feedback
setup_cmd23 = LOG USB1 GPGGARTK ONTIME 1

# 18. For post-processing: raw IMU samples (every one, at the IMU rate) and the
# INS covariances (attitude, velocity and position uncertainty)
setup_cmd24 = LOG USB1 RAWIMUSB ONNEW
setup_cmd25 = LOG USB1 INSCOVSB ONTIME 1

# Shutdown
shutdown_cmd1 = UNLOGALL

)"""";

int main(int argc, char** argv)
{
  try
  {
    // Init ROS:
    rclcpp::init(argc, argv);

    auto node = std::make_shared<mrpt_sensors::GenericSensorNode>(node_name);

    // Node state for INS management
    NovatelNodeState state;
    auto logger = node->get_logger();

    // Declare additional parameters for external IMU azimuth support
    node->declare_parameter("external_imu_topic", "");
    node->declare_parameter("use_external_imu_azimuth", false);
    node->declare_parameter("external_imu_max_age_sec", 2.0);
    node->declare_parameter("external_imu_azimuth_deg_for_yaw_zero", 0.0);
    node->declare_parameter("alignment_mode", "UNAIDED");
    node->declare_parameter("novatel_init_azimuth", "0.0 25.0");  // "azimuth_deg std_deg"
    node->declare_parameter("approx_time_from_system_clock", false);
    node->declare_parameter("approx_position", "");  // "lat_deg lon_deg height_m"
    node->declare_parameter("ins_positions_before_gnss_fix", false);
    node->declare_parameter("init_azimuth_from_gnss_course", false);
    node->declare_parameter("gnss_course_odometry_topic", "");

    // Numbers that may come as "3" or "3.0" (e.g. from launch arguments):
    const auto declare_number = [&node](const std::string& name, double defaultValue)
    {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.dynamic_typing = true;
      const auto& v = node->declare_parameter(name, rclcpp::ParameterValue(defaultValue), desc);
      if (v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
      {
        return static_cast<double>(v.get<int64_t>());
      }
      return v.get<double>();
    };

    // Get parameters
    std::string external_imu_topic = node->get_parameter("external_imu_topic").as_string();
    state.use_external_imu_azimuth = node->get_parameter("use_external_imu_azimuth").as_bool();
    state.external_imu_max_age_sec = node->get_parameter("external_imu_max_age_sec").as_double();
    state.external_imu_azimuth_deg_for_yaw_zero =
        node->get_parameter("external_imu_azimuth_deg_for_yaw_zero").as_double();
    state.approx_time_from_system_clock =
        node->get_parameter("approx_time_from_system_clock").as_bool();
    const std::string approx_pos_str = node->get_parameter("approx_position").as_string();
    if (!approx_pos_str.empty())
    {
      // Parse and re-format the numbers, so no arbitrary text reaches the receiver
      double lat = 0;
      double lon = 0;
      double height = 0;
      char trailing = 0;
      if (sscanf(approx_pos_str.c_str(), "%lf %lf %lf %c", &lat, &lon, &height, &trailing) == 3)
      {
        state.approx_position = mrpt::format("%.9f %.9f %.3f", lat, lon, height);
      }
      else
      {
        RCLCPP_ERROR(
            logger, "Invalid 'approx_position' (expected 'lat_deg lon_deg height_m'): '%s'",
            approx_pos_str.c_str());
      }
    }
    state.ins_positions_before_gnss_fix =
        node->get_parameter("ins_positions_before_gnss_fix").as_bool();
    state.init_azimuth_from_gnss_course =
        node->get_parameter("init_azimuth_from_gnss_course").as_bool();
    state.gnss_course_min_distance = declare_number("gnss_course_min_distance", 3.0);
    state.gnss_course_max_lateral = declare_number("gnss_course_max_lateral", 0.03);
    state.gnss_course_azimuth_std_deg = declare_number("gnss_course_azimuth_std_deg", 5.0);
    const std::string gnss_course_odometry_topic =
        node->get_parameter("gnss_course_odometry_topic").as_string();
    if (state.init_azimuth_from_gnss_course)
    {
      state.gnss_course_use_gyro = !external_imu_topic.empty();
      state.gnss_course_use_odometry = !gnss_course_odometry_topic.empty();
    }

    // Parse manual azimuth parameter
    std::string az_str = node->get_parameter("novatel_init_azimuth").as_string();
    if (sscanf(
            az_str.c_str(), "%lf %lf", &state.manual_init_azimuth_deg,
            &state.manual_init_azimuth_std_deg) < 1)
    {
      state.manual_init_azimuth_deg = 0.0;
      state.manual_init_azimuth_std_deg = 25.0;
    }

    RCLCPP_INFO(
        logger, "Manual azimuth: %.2f deg (std: %.2f deg)", state.manual_init_azimuth_deg,
        state.manual_init_azimuth_std_deg);

    // Subscribe to external IMU if topic is specified
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
    if (!external_imu_topic.empty())
    {
      RCLCPP_INFO(logger, "Subscribing to external IMU topic: %s", external_imu_topic.c_str());

      imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
          external_imu_topic, rclcpp::SensorDataQoS(),
          [&state, &logger](const sensor_msgs::msg::Imu::SharedPtr msg)
          {
            std::lock_guard<std::mutex> lock(state.mutex);

            // Gyro rotation, to reject turns in the GNSS course azimuth:
            if (state.gnss_course_use_gyro)
            {
              auto& c = state.gnss_course;
              const double stamp = rclcpp::Time(msg->header.stamp).seconds();
              const double dt = stamp - c.gyro_last_stamp;
              if (c.gyro_last_stamp > 0 && dt > 0 && dt < 0.1)
              {
                c.gyro.x += msg->angular_velocity.x * dt;
                c.gyro.y += msg->angular_velocity.y * dt;
                c.gyro.z += msg->angular_velocity.z * dt;
              }
              c.gyro_last_stamp = stamp;
              c.gyro_rx_time = mrpt::Clock::nowDouble();
            }

            // Check if orientation is valid
            if (msg->orientation_covariance[0] < 0)
            {
              state.external_imu.valid = false;
              return;
            }

            state.external_imu.azimuth_deg =
                quaternionToAzimuthDeg(*msg, state.external_imu_azimuth_deg_for_yaw_zero);

            // Extract yaw uncertainty from covariance
            if (msg->orientation_covariance[8] > 0)
            {
              state.external_imu.azimuth_std_deg =
                  std::sqrt(msg->orientation_covariance[8]) * 180.0 / M_PI;
            }
            else
            {
              state.external_imu.azimuth_std_deg = 10.0;
            }

            state.external_imu.timestamp = msg->header.stamp;
            state.external_imu.valid = true;

            RCLCPP_DEBUG(
                logger, "External IMU azimuth: %.2f deg (std: %.2f deg)",
                state.external_imu.azimuth_deg, state.external_imu.azimuth_std_deg);
          });
    }

    // Forward speed, to reject driving backward in the GNSS course azimuth:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub;
    if (state.gnss_course_use_odometry)
    {
      odom_sub = node->create_subscription<nav_msgs::msg::Odometry>(
          gnss_course_odometry_topic, rclcpp::SensorDataQoS(),
          [&state](const nav_msgs::msg::Odometry::SharedPtr msg)
          {
            std::lock_guard<std::mutex> lock(state.mutex);
            state.gnss_course.odom_speed = msg->twist.twist.linear.x;
            state.gnss_course.odom_rx_time = mrpt::Clock::nowDouble();
          });
    }

    // Service to send custom commands to Novatel
    auto send_command_srv = node->create_service<novatel_oem6_msgs::srv::SendNovatelCommand>(
        "~/send_novatel_command",
        [&state, &logger](
            const std::shared_ptr<novatel_oem6_msgs::srv::SendNovatelCommand::Request> request,
            std::shared_ptr<novatel_oem6_msgs::srv::SendNovatelCommand::Response> response)
        {
          if (!state.gps_interface)
          {
            RCLCPP_ERROR(logger, "GPS interface not available for sending commands");
            response->done_ok = false;
            return;
          }

          std::string cmd = request->command + "\r\n";
          RCLCPP_INFO(logger, "Sending custom command: %s", request->command.c_str());

          response->done_ok = state.gps_interface->sendCustomCommand(cmd.c_str(), cmd.length());

          if (response->done_ok)
          {
            RCLCPP_INFO(logger, "Command sent successfully");
          }
          else
          {
            RCLCPP_ERROR(logger, "Failed to send command");
          }
        });

    RCLCPP_INFO(logger, "Service '~/send_novatel_command' ready");

    // Publishers for Novatel binary messages
    NovatelPublishers nvt_pubs;

    // Custom GPS observation processing

    node->custom_process_sensor =
        [&node, &state, &logger, &nvt_pubs](const mrpt::obs::CObservation::Ptr& obs)
    {
      auto o = std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(obs);
      if (!o)
      {
        return;
      }

      // create_header() falls back to the current time for invalid GNSS stamps:
      const std_msgs::msg::Header msgHeader = node->create_header(*o);

      node->ensure_publisher_exists<sensor_msgs::msg::NavSatFix>(node->gps_publisher_);

      // Publish Novatel binary messages as ROS2 messages
      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_BESTPOS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_BESTPOS>();
        ensurePublisher<novatel_oem6_msgs::msg::BESTPOS>(
            nvt_pubs.bestpos, node.get(), "~/novatel/bestpos");
        nvt_pubs.bestpos->publish(convertBESTPOS(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_INSPVAS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_INSPVAS>();
        ensurePublisher<novatel_oem6_msgs::msg::INSPVAS>(
            nvt_pubs.inspvas, node.get(), "~/novatel/inspvas");
        nvt_pubs.inspvas->publish(convertINSPVAS(msg, msgHeader));

        auto ins_status = static_cast<InsStatus>(msg.fields.ins_status);
        {
          std::lock_guard<std::mutex> lock(state.mutex);
          if (ins_status != state.last_ins_status)
          {
            RCLCPP_INFO(
                logger, "INS status: %s -> %s", insStatusToString(state.last_ins_status),
                insStatusToString(ins_status));
            state.last_ins_status = ins_status;

            if (ins_status == InsStatus::INS_WAITING_AZIMUTH ||
                ins_status == InsStatus::INS_ALIGNING || ins_status == InsStatus::INS_INACTIVE)
            {
              state.azimuth_sent = false;
            }
          }
        }
        checkAndSendAzimuth(state, *node, logger);
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_INSCOVS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_INSCOVS>();
        ensurePublisher<novatel_oem6_msgs::msg::INSCOVS>(
            nvt_pubs.inscovs, node.get(), "~/novatel/inscovs");
        nvt_pubs.inscovs->publish(convertINSCOVS(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_RAWIMUS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_RAWIMUS>();
        ensurePublisher<novatel_oem6_msgs::msg::RAWIMUS>(
            nvt_pubs.rawimus, node.get(), "~/novatel/rawimus");
        nvt_pubs.rawimus->publish(convertRAWIMUS(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_MARKPOS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_MARKPOS>();
        ensurePublisher<novatel_oem6_msgs::msg::MARKPOS>(
            nvt_pubs.markpos, node.get(), "~/novatel/markpos");
        nvt_pubs.markpos->publish(convertMARKPOS(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_MARKTIME>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_MARKTIME>();
        ensurePublisher<novatel_oem6_msgs::msg::MARKTIME>(
            nvt_pubs.marktime, node.get(), "~/novatel/marktime");
        nvt_pubs.marktime->publish(convertMARKTIME(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_MARK2TIME>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_MARK2TIME>();
        ensurePublisher<novatel_oem6_msgs::msg::MARK2TIME>(
            nvt_pubs.mark2time, node.get(), "~/novatel/mark2time");
        nvt_pubs.mark2time->publish(convertMARK2TIME(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_IONUTC>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_IONUTC>();
        ensurePublisher<novatel_oem6_msgs::msg::IONUTC>(
            nvt_pubs.ionutc, node.get(), "~/novatel/ionutc");
        nvt_pubs.ionutc->publish(convertIONUTC(msg, msgHeader));
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_RAWEPHEM>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_RAWEPHEM>();
        ensurePublisher<novatel_oem6_msgs::msg::RAWEPHEM>(
            nvt_pubs.rawephem, node.get(), "~/novatel/rawephem");
        nvt_pubs.rawephem->publish(convertRAWEPHEM(msg, msgHeader));
      }

      // RANGECMP has no static msg_type, so getMsgByClass() cannot be used:
      if (o->hasMsgType(mrpt::obs::gnss::NV_OEM6_RANGECMP))
      {
        const auto* msg = dynamic_cast<const mrpt::obs::gnss::Message_NV_OEM6_RANGECMP*>(
            o->getMsgByType(mrpt::obs::gnss::NV_OEM6_RANGECMP));
        if (msg)
        {
          ensurePublisher<novatel_oem6_msgs::msg::RANGECMP>(
              nvt_pubs.rangecmp, node.get(), "~/novatel/rangecmp");
          nvt_pubs.rangecmp->publish(convertRANGECMP(*msg, msgHeader));
        }
      }

      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_RXSTATUS>())
      {
        const auto& msg = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_RXSTATUS>();
        ensurePublisher<novatel_oem6_msgs::msg::RXSTATUS>(
            nvt_pubs.rxstatus, node.get(), "~/novatel/rxstatus");
        nvt_pubs.rxstatus->publish(convertRXSTATUS(msg, msgHeader));
      }

      std::optional<std::array<double, 3>> enu_sigmas;
      if (o->hasMsgClass<mrpt::obs::gnss::Message_NV_OEM6_BESTPOS>())
      {
        const auto& bestpos = o->getMsgByClass<mrpt::obs::gnss::Message_NV_OEM6_BESTPOS>();

        static uint32_t last_sol_stat = 0xFFFFFFFF;
        static uint32_t last_pos_type = 0xFFFFFFFF;

        {
          std::lock_guard<std::mutex> lock(state.mutex);
          state.bestpos_stamp = mrpt::Clock::nowDouble();
          state.position_type = bestpos.fields.position_type;
          state.diff_age = bestpos.fields.diff_age;
          state.base_station_id = fixedCharsToString(bestpos.fields.base_station_id, 4);

          if (!state.had_gnss_solution &&
              bestpos.fields.solution_stat ==
                  mrpt::obs::gnss::nv_oem6_solution_status::SOL_COMPUTED &&
              isGnssPositionType(bestpos.fields.position_type))
          {
            state.had_gnss_solution = true;
            RCLCPP_INFO(logger, "First GNSS solution since startup");
          }
        }
        sendStartupAiding(state, bestpos, logger);
        updateGnssCourse(state, bestpos, logger);

        if (bestpos.fields.solution_stat != last_sol_stat ||
            bestpos.fields.position_type != last_pos_type)
        {
          last_sol_stat = bestpos.fields.solution_stat;
          last_pos_type = bestpos.fields.position_type;
          RCLCPP_INFO(logger, "BESTPOS: sol_status=%u, pos_type=%u", last_sol_stat, last_pos_type);
        }
        auto& enu_sgm = enu_sigmas.emplace();
        enu_sgm[0] = bestpos.fields.lon_sigma;
        enu_sgm[1] = bestpos.fields.lat_sigma;
        enu_sgm[2] = bestpos.fields.hgt_sigma;
      }

      if (VERBOSE)
      {
        constexpr double DEBUG_LOG_THROTTLE_PERIOD = 5.0;
        static double debugLogThrottleLastStamp = 0;
        if (const double tNow = mrpt::Clock::nowDouble();
            tNow > debugLogThrottleLastStamp + DEBUG_LOG_THROTTLE_PERIOD)
        {
          debugLogThrottleLastStamp = tNow;
          std::stringstream ss;
          o->getDescriptionAsText(ss);
          RCLCPP_INFO(node->get_logger(), "%s", ss.str().c_str());
        }
      }

      auto msg = sensor_msgs::msg::NavSatFix();

      bool valid = mrpt::ros2bridge::toROS(*o, msgHeader, msg);
      if (valid)
      {
        if (enu_sigmas.has_value())
        {
          msg.position_covariance_type =
              sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

          msg.position_covariance.fill(0);
          msg.position_covariance[0 * 3 + 0] = mrpt::square((*enu_sigmas)[0]);
          msg.position_covariance[1 * 3 + 1] = mrpt::square((*enu_sigmas)[1]);
          msg.position_covariance[2 * 3 + 2] = mrpt::square((*enu_sigmas)[2]);
        }

        bool publishAsNoFix = false;
        {
          std::lock_guard<std::mutex> lock(state.mutex);
          publishAsNoFix = !state.had_gnss_solution && !state.ins_positions_before_gnss_fix;
        }
        if (publishAsNoFix && msg.status.status != sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
        {
          RCLCPP_INFO_THROTTLE(
              logger, *node->get_clock(), 30000,
              "No GNSS solution since startup: publishing receiver positions as NO_FIX");
          msg.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
        }

        node->gps_publisher_->publish(msg);
      }
    };

    // Initialize node with sensor configuration
    node->init(
        sensorConfig,
        {
            {"process_rate", "PROCESS_RATE", "100", false},
            {"novatel_main_serial_port", "NOVATEL_SERIAL_PORT", "", true},
            {"serial_baud_rate", "SERIAL_BAUD_RATE", "115200", false},
            {"raw_dump_file", "RAW_DUMP_FILE", "", false},
            {"novatel_imu_orientation", "SETIMUORIENTATION", "6", false},
            {"novatel_veh_body_rotation", "VEHICLEBODYROTATION", "0.0 0.0 0.0 0.5 0.5 0.5", false},
            {"novatel_imu_to_ant_offset", "SETIMUTOANTOFFSET", "0.0 0.0 0.0 0.05 0.05 0.05", false},
            {"novatel_ins_offset", "SETINSOFFSET", "0.0 0.0 0.0", false},
            {"alignment_mode", "ALIGNMENT_MODE", "UNAIDED", false},
            {"sensor_pose_x", "SENSOR_POSE_X", "0", false},
            {"sensor_pose_y", "SENSOR_POSE_Y", "0", false},
            {"sensor_pose_z", "SENSOR_POSE_Z", "0", false},
        },
        {"GPS"});

    // Get pointer to GPS interface for sending commands
    auto* gps = node->getSensor<mrpt::hwdrivers::CGPSInterface>(0);
    if (gps)
    {
      state.gps_interface = gps;
      RCLCPP_INFO(logger, "GPS interface acquired for runtime commands");
    }
    else
    {
      RCLCPP_WARN(logger, "Could not get GPS interface - runtime commands disabled");
    }

    // Check the GNSS course options: on error, it is disabled (the manual or the
    // external IMU azimuth is used instead).
    if (state.init_azimuth_from_gnss_course)
    {
      // The azimuth refers to the SPAN frame +Y axis, which is the vehicle
      // forward axis only with no Z rotation in VEHICLEBODYROTATION:
      const std::string body_rot = node->get_parameter("novatel_veh_body_rotation").as_string();
      double rot_x = 0;
      double rot_y = 0;
      double rot_z = 0;
      std::string problem;
      if (state.gnss_course_min_distance < 1.0)
      {
        problem = "'gnss_course_min_distance' must be >= 1 m";
      }
      else if (state.gnss_course_max_lateral <= 0)
      {
        problem = "'gnss_course_max_lateral' must be > 0";
      }
      else if (
          state.gnss_course_azimuth_std_deg < 0.0002778 || state.gnss_course_azimuth_std_deg > 45.0)
      {
        problem = "'gnss_course_azimuth_std_deg' must be within [0.0002778, 45] deg";
      }
      else if (
          sscanf(body_rot.c_str(), "%lf %lf %lf", &rot_x, &rot_y, &rot_z) != 3 ||
          std::abs(rot_z) > 1e-6)
      {
        problem =
            "it needs the SPAN +Y axis forward, i.e. a zero Z angle in "
            "'novatel_veh_body_rotation' (got '" +
            body_rot + "')";
      }
      if (!problem.empty())
      {
        RCLCPP_ERROR(logger, "init_azimuth_from_gnss_course disabled: %s", problem.c_str());
        std::lock_guard<std::mutex> lock(state.mutex);
        state.init_azimuth_from_gnss_course = false;
        state.gnss_course_use_gyro = false;
        state.gnss_course_use_odometry = false;
      }
      else
      {
        RCLCPP_INFO(
            logger,
            "Initial INS azimuth from the GNSS course: straight forward track >= %.1f m (max "
            "lateral deviation %.2f m), std %.1f deg",
            state.gnss_course_min_distance, state.gnss_course_max_lateral,
            state.gnss_course_azimuth_std_deg);
        if (!state.gnss_course_use_gyro)
        {
          RCLCPP_WARN(
              logger, "No 'external_imu_topic': turns after the straight drive go undetected");
        }
        if (!state.gnss_course_use_odometry)
        {
          RCLCPP_WARN(
              logger,
              "No 'gnss_course_odometry_topic': driving backward goes undetected (180 deg error)");
        }
        node->diagnostics().add(
            "INS azimuth from GNSS course",
            [&state](diagnostic_updater::DiagnosticStatusWrapper& stat)
            { gnssCourseDiagnostics(stat, state); });
      }
    }

    // NTRIP corrections, forwarded in their own thread so neither a slow
    // caster nor a lost link delays the GNSS data:
    mrpt_sensors::NtripForwarder::Parameters ntrip_params;
    ntrip_params.serial_port =
        node->declare_parameter<std::string>("novatel_ntrip_serial_port", "");
    ntrip_params.caster.server =
        node->declare_parameter<std::string>("ntrip_server", "www.euref-ip.net");
    ntrip_params.caster.port =
        std::stoi(node->declare_parameter<std::string>("ntrip_port", "2101"));
    ntrip_params.caster.mountpoint =
        node->declare_parameter<std::string>("ntrip_mount_point", "ALME00ESP0");
    ntrip_params.caster.user = node->declare_parameter<std::string>("ntrip_user", "");
    ntrip_params.caster.password = node->declare_parameter<std::string>("ntrip_password", "");
    ntrip_params.stream_timeout = declare_number("ntrip_stream_timeout", 10.0);
    ntrip_params.reconnect_delay = declare_number("ntrip_reconnect_delay", 5.0);
    ntrip_params.send_gga = node->declare_parameter("ntrip_send_gga", true);

    std::unique_ptr<mrpt_sensors::NtripForwarder> ntrip;
    if (ntrip_params.serial_port.empty() || ntrip_params.caster.server.empty() ||
        ntrip_params.caster.mountpoint.empty())
    {
      RCLCPP_WARN(
          logger,
          "NTRIP corrections disabled: 'novatel_ntrip_serial_port', 'ntrip_server' and "
          "'ntrip_mount_point' are required.");
    }
    else
    {
      ntrip = std::make_unique<mrpt_sensors::NtripForwarder>(ntrip_params, logger);
      node->diagnostics().add(
          "NTRIP status",
          [&ntrip, &state](diagnostic_updater::DiagnosticStatusWrapper& stat)
          {
            if (ntrip)
            {
              ntripDiagnostics(stat, *ntrip, state);
            }
          });
      ntrip->start();
    }

    node->run();

    ntrip.reset();

    rclcpp::shutdown();
    return 0;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR_STREAM(
        rclcpp::get_logger(""), "Exception in " << node_name << " main(): " << e.what());
    return 1;
  }
}