// this is for emacs file handling -*- mode: c++; indent-tabs-mode: nil -*-

// -- BEGIN LICENSE BLOCK ----------------------------------------------

/*!
*  Copyright (C) 2023, Lowpad, Bleskensgraaf, Netherlands*
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*    http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.

*/

// -- END LICENSE BLOCK ------------------------------------------------

//----------------------------------------------------------------------
/*!
 * \file SickSafetyscanners.h
 *
 * \author  Rein Appeldoorn <rein.appeldoorn@lowpad.com>
 * \date    2023-09-07
 */
//----------------------------------------------------------------------

#include <sick_safetyscanners2/SickSafetyscanners.hpp>

#include <ctime>

namespace sick {
rcl_interfaces::msg::SetParametersResult SickSafetyscanners::parametersCallback(
    std::vector<rclcpp::Parameter> parameters) {
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "";

  bool update_sensor_config = false;

  for (const auto &param : parameters) {
    if (param.get_name().rfind("diagnostic_updater.", 0) == 0) {
      continue;
    }

    std::stringstream ss;
    ss << "{" << param.get_name() << ", " << param.value_to_string() << "}";
    RCLCPP_INFO(getLogger(), "Got parameter: '%s'", ss.str().c_str());

    if (param.get_name() == "frame_id") {
      m_config.m_frame_id = param.value_to_string();
    } else if (param.get_name() == "host_ip") {
      m_config.m_communications_settings.host_ip =
          boost::asio::ip::make_address_v4(param.value_to_string());
      update_sensor_config = true;
    } else if (param.get_name() == "host_udp_port") {
      m_config.m_communications_settings.host_udp_port = param.as_int();
      update_sensor_config = true;
    } else if (param.get_name() == "channel") {
      m_config.m_communications_settings.channel = param.as_int();
      update_sensor_config = true;
    } else if (param.get_name() == "channel_enabled") {
      m_config.m_communications_settings.enabled = param.as_bool();
      update_sensor_config = true;
    } else if (param.get_name() == "skip") {
      m_config.m_communications_settings.publishing_frequency =
          skipToPublishFrequency(param.as_int());
      update_sensor_config = true;
    } else if (param.get_name() == "angle_start") {
      m_config.m_communications_settings.start_angle =
          sick::radToDeg(param.as_double()) - m_config.m_angle_offset;
      update_sensor_config = true;
    } else if (param.get_name() == "angle_end") {
      m_config.m_communications_settings.end_angle =
          sick::radToDeg(param.as_double()) - m_config.m_angle_offset;
      update_sensor_config = true;
    } else if (param.get_name() == "time_offset") {
      m_config.m_time_offset = param.as_double();
    } else if (param.get_name() == "general_system_state") {
      // TODO improve
      m_config.m_communications_settings.features =
          (m_config.m_communications_settings.features & ~(1UL << 0)) |
          (param.as_bool() << 0);
      update_sensor_config = true;
    } else if (param.get_name() == "derived_settings") {
      m_config.m_communications_settings.features =
          (m_config.m_communications_settings.features & ~(1UL << 1)) |
          (param.as_bool() << 1);
      update_sensor_config = true;
    } else if (param.get_name() == "measurement_data") {
      m_config.m_communications_settings.features =
          (m_config.m_communications_settings.features & ~(1UL << 2)) |
          (param.as_bool() << 2);
      update_sensor_config = true;
    } else if (param.get_name() == "intrusion_data") {
      m_config.m_communications_settings.features =
          (m_config.m_communications_settings.features & ~(1UL << 3)) |
          (param.as_bool() << 3);
      update_sensor_config = true;
    } else if (param.get_name() == "application_io_data") {
      m_config.m_communications_settings.features =
          (m_config.m_communications_settings.features & ~(1UL << 4)) |
          (param.as_bool() << 4);
      update_sensor_config = true;
    } else if (param.get_name() == "min_intensities") {
      m_config.m_min_intensities = param.as_double();
    } else {
      throw std::runtime_error("Parameter is not dynamic reconfigurable");
    }
  }

  // Without a device the settings are sent with the next reconnect
  if (update_sensor_config && m_device) {
    m_device->changeSensorSettings(m_config.m_communications_settings);
    m_last_data_time = std::chrono::steady_clock::now();
  }

  m_config.setupMsgCreator();

  return result;
}

std::unique_ptr<sick::AsyncSickSafetyScanner>
SickSafetyscanners::createDevice() {
  if (m_config.m_communications_settings.host_ip.is_multicast()) {
    return std::make_unique<sick::AsyncSickSafetyScanner>(
        m_config.m_sensor_ip, m_config.m_tcp_port,
        m_config.m_communications_settings, m_config.m_interface_ip,
        m_data_callback);
  }
  return std::make_unique<sick::AsyncSickSafetyScanner>(
      m_config.m_sensor_ip, m_config.m_tcp_port,
      m_config.m_communications_settings, m_data_callback);
}

void SickSafetyscanners::connectDevice() {
  // Release the old device first, a fixed UDP port cannot be bound twice
  m_device.reset();
  m_device = createDevice();

  RCLCPP_INFO(getLogger(), "Communication to Sensor set up");

  // Read sensor specific configurations
  readTypeCodeSettings();
  readMetadata();
  readFirmwareVersion();

  if (m_config.m_use_pers_conf) {
    readPersistentConfig();
  }

  m_config.setupMsgCreator();
}

void SickSafetyscanners::startDevice() {
  m_device->run();
  m_device->changeSensorSettings(m_config.m_communications_settings);
}

void SickSafetyscanners::handleConnectionError(const std::exception &e) {
  if (m_config.m_data_timeout <= 0.0) {
    throw;
  }
  m_device.reset();
  RCLCPP_WARN(getLogger(), "Connecting to sensor failed, retrying: %s",
              e.what());
}

void SickSafetyscanners::setupCommunication(
    std::function<void(const sick::datastructure::Data &)> callback) {
  m_data_callback = [this, callback](const sick::datastructure::Data &data) {
    m_last_data_time = std::chrono::steady_clock::now();
    callback(data);
  };

  try {
    connectDevice();
  } catch (const std::exception &e) {
    handleConnectionError(e);
  }
}

double SickSafetyscanners::secondsWithoutData() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                       m_last_data_time.load())
      .count();
}

bool SickSafetyscanners::dataTimedOut() const {
  return m_config.m_data_timeout > 0.0 &&
         m_config.m_communications_settings.enabled &&
         secondsWithoutData() > m_config.m_data_timeout;
}

void SickSafetyscanners::checkDataTimeout() {
  if (!dataTimedOut()) {
    return;
  }

  RCLCPP_WARN(getLogger(), "No data from sensor for %.1f s, connecting",
              secondsWithoutData());
  try {
    connectDevice();
    startDevice();
    RCLCPP_INFO(getLogger(), "Connected to sensor");
  } catch (const std::exception &e) {
    handleConnectionError(e);
  }
}

void SickSafetyscanners::stopCommunication() {
  m_data_timeout_timer.reset();
  if (m_device) {
    m_device->stop();
  }
  m_diagnosed_laser_scan_publisher.reset();
  m_diagnostic_updater.reset();
}

std::string boolToString(bool b) { return b ? "true" : "false"; }

void SickSafetyscanners::sensorDiagnostics(
    diagnostic_updater::DiagnosticStatusWrapper &diagnostic_status) {
  diagnostic_status.addf("Seconds without data", "%.1f", secondsWithoutData());
  if (dataTimedOut()) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                              "No data from sensor");
    return;
  }

  const sick_safetyscanners2_interfaces::msg::DataHeader &header =
      m_last_raw_msg.header;
  if (header.timestamp_time == 0 && header.timestamp_date == 0) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE,
                              "Could not get sensor state");
    return;
  }

  diagnostic_status.addf("Version version", "%c", header.version_version);
  diagnostic_status.addf("Version major version", "%u",
                         header.version_major_version);
  diagnostic_status.addf("Version minor version", "%u",
                         header.version_minor_version);
  diagnostic_status.addf("Version release", "%u", header.version_release);
  diagnostic_status.addf(
      "Firmware version", "%s",
      m_config.m_firmware_version.getFirmwareVersion().c_str());
  diagnostic_status.addf("Serial number of device", "%u",
                         header.serial_number_of_device);
  diagnostic_status.addf("Serial number of channel plug", "%u",
                         header.serial_number_of_channel_plug);
  diagnostic_status.addf("App checksum", "%08X",
                         m_config.m_metadata.getAppChecksum());
  diagnostic_status.addf("Overall checksum", "%08X",
                         m_config.m_metadata.getOverallChecksum());
  diagnostic_status.addf("Channel number", "%u", header.channel_number);
  diagnostic_status.addf("Sequence number", "%u", header.sequence_number);
  diagnostic_status.addf("Scan number", "%u", header.scan_number);
  diagnostic_status.addf("Timestamp date", "%u", header.timestamp_date);
  diagnostic_status.addf("Timestamp time", "%u", header.timestamp_time);

  const sick_safetyscanners2_interfaces::msg::GeneralSystemState &state =
      m_last_raw_msg.general_system_state;
  diagnostic_status.add("Run mode active", boolToString(state.run_mode_active));
  diagnostic_status.add("Standby mode active",
                        boolToString(state.standby_mode_active));
  diagnostic_status.add("Contamination warning",
                        boolToString(state.contamination_warning));
  diagnostic_status.add("Contamination error",
                        boolToString(state.contamination_error));
  diagnostic_status.add("Reference contour status",
                        boolToString(state.reference_contour_status));
  diagnostic_status.add("Manipulation status",
                        boolToString(state.manipulation_status));
  diagnostic_status.addf("Current monitoring case no table 1", "%u",
                         state.current_monitoring_case_no_table_1);
  diagnostic_status.addf("Current monitoring case no table 2", "%u",
                         state.current_monitoring_case_no_table_2);
  diagnostic_status.addf("Current monitoring case no table 3", "%u",
                         state.current_monitoring_case_no_table_3);
  diagnostic_status.addf("Current monitoring case no table 4", "%u",
                         state.current_monitoring_case_no_table_4);
  diagnostic_status.add("Application error",
                        boolToString(state.application_error));
  diagnostic_status.add("Device error", boolToString(state.device_error));

  if (state.device_error) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                              "Device error");
  } else if (state.application_error) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                              "Application error");
  } else if (state.contamination_error) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                              "Contamination error");
  } else if (state.contamination_warning) {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
                              "Contamination warning");
  } else {
    diagnostic_status.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "OK");
  }
}

bool SickSafetyscanners::getFieldData(
    const std::shared_ptr<
        sick_safetyscanners2_interfaces::srv::FieldData::Request>
        request,
    std::shared_ptr<sick_safetyscanners2_interfaces::srv::FieldData::Response>
        response) {
  // Suppress warning of unused request variable due to empty request fields
  (void)request;

  std::vector<sick::datastructure::FieldData> fields;
  datastructure::DeviceName device_name;
  std::vector<sick::datastructure::MonitoringCaseData> monitoring_cases;
  if (!m_device) {
    RCLCPP_ERROR(getLogger(), "No field data: sensor not connected");
    return false;
  }
  try {
    m_device->requestFieldData(fields);
    m_device->requestDeviceName(device_name);
    m_device->requestMonitoringCases(monitoring_cases);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(getLogger(), "No field data: %s", e.what());
    return false;
  }

  for (size_t i = 0; i < fields.size(); i++) {
    sick::datastructure::FieldData field = fields.at(i);
    sick_safetyscanners2_interfaces::msg::Field field_msg;

    field_msg.start_angle =
        degToRad(field.getStartAngle() + m_config.m_angle_offset);
    field_msg.angular_resolution = degToRad(field.getAngularBeamResolution());
    field_msg.protective_field = field.getIsProtectiveField();

    std::vector<uint16_t> ranges = field.getBeamDistances();
    for (size_t j = 0; j < ranges.size(); j++) {
      field_msg.ranges.push_back(static_cast<float>(ranges.at(j)) * 1e-3);
    }

    response->fields.push_back(field_msg);
  }

  response->device_name = device_name.getDeviceName();

  for (const auto &monitoring_case : monitoring_cases) {
    sick_safetyscanners2_interfaces::msg::MonitoringCase monitoring_case_msg;

    monitoring_case_msg.monitoring_case_number =
        monitoring_case.getMonitoringCaseNumber();
    std::vector<uint16_t> mon_fields = monitoring_case.getFieldIndices();
    std::vector<bool> mon_fields_valid = monitoring_case.getFieldsValid();
    for (size_t j = 0; j < mon_fields.size(); j++) {
      monitoring_case_msg.fields.push_back(mon_fields.at(j));
      monitoring_case_msg.fields_valid.push_back(mon_fields_valid.at(j));
    }
    response->monitoring_cases.push_back(monitoring_case_msg);
  }

  return true;
}

bool SickSafetyscanners::getStatusOverview(
    const std::shared_ptr<
        sick_safetyscanners2_interfaces::srv::StatusOverview::Request>
        request,
    std::shared_ptr<
        sick_safetyscanners2_interfaces::srv::StatusOverview::Response>
        response) {
  (void)request;

  sick::datastructure::StatusOverview d;
  if (!m_device) {
    RCLCPP_ERROR(getLogger(), "No status overview: sensor not connected");
    return false;
  }
  try {
    m_device->requestStatusOverview(d);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(getLogger(), "No status overview: %s", e.what());
    return false;
  }

  response->version_c_version = d.getVersionCVersion();
  response->version_major_version_number = d.getVersionMajorVersionNumber();
  response->version_minor_version_number = d.getVersionMinorVersionNumber();
  response->version_release_number = d.getVersionReleaseNumber();

  response->device_state = d.getDeviceState();
  response->config_state = d.getConfigState();
  response->application_state = d.getApplicationState();
  response->current_time_power_on_count = d.getCurrentTimePowerOnCount();

  response->current_time_date = d.getCurrentTimeDate();
  response->current_time_time = d.getCurrentTimeTime();
  response->current_time =
      getDateString(response->current_time_date, response->current_time_time);

  response->error_info_code = d.getErrorInfoCode();

  response->error_info_time_date = d.getErrorInfoDate();
  response->error_info_time_time = d.getErrorInfoTime();
  response->error_info_time =
      getDateString(response->error_info_time_date, response->error_info_time_time);

  return true;
}

std::string SickSafetyscanners::getDateString(uint32_t days_since_1972, uint32_t milli_seconds) {
  // 730 days from Jan 1 1970 to Jan 1 1972.
  std::time_t t =
      (730 + static_cast<std::time_t>(days_since_1972)) * 24 * 3600 +
      milli_seconds / 1000;
  char buffer[40];
  std::string retval;
  std::strftime(buffer, 40, "%F %X", std::gmtime(&t));
  retval = buffer;
  return retval;
}

void SickSafetyscanners::readTypeCodeSettings() {
  RCLCPP_INFO(getLogger(), "Reading Type code settings");
  sick::datastructure::TypeCode type_code;
  m_device->requestTypeCode(type_code);
  m_config.m_communications_settings.e_interface_type =
      type_code.getInterfaceType();
  m_config.m_range_min = 0.1;
  m_config.m_range_max = type_code.getMaxRange();
}

void SickSafetyscanners::readPersistentConfig() {
  RCLCPP_INFO(getLogger(), "Reading Persistent Configuration");
  sick::datastructure::ConfigData config_data;
  m_device->requestPersistentConfig(config_data);
  m_config.m_communications_settings.start_angle = config_data.getStartAngle();
  m_config.m_communications_settings.end_angle = config_data.getEndAngle();
}

void SickSafetyscanners::readMetadata() {
  RCLCPP_INFO(getLogger(), "Reading Metadata");
  m_device->requestConfigMetadata(m_config.m_metadata);
}

void SickSafetyscanners::readFirmwareVersion() {
  RCLCPP_INFO(getLogger(), "Reading firmware version");
  m_device->requestFirmwareVersion(m_config.m_firmware_version);
}
} // namespace sick
