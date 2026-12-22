/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <calibration/DeviceVersion.h>
#include <sophus/se3.hpp>

namespace projectaria::tools::calibration {

/**
 * @brief This class retrieves fixed CAD extrinsics values for Aria Device
 */
class DeviceCadExtrinsics {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
 public:
  DeviceCadExtrinsics() = default;

  /** Loads explicit sensor poses in CPF from a CAD CSV. The inverse pose of the origin sensor
   * defines `T_Device_Cpf`. An empty CSV provides no CAD poses. Each number is read as a decimal
   * or hexadecimal `std::strtod` number in the "C" locale, so '.' is the decimal point whatever
   * locale is installed. A field that is not one finite number, or a nonzero number that
   * underflows to zero, throws `std::invalid_argument`; a subnormal number is kept.
   */
  static DeviceCadExtrinsics fromCsv(const std::string& csv, const std::string& originSensorLabel);
  /** The first line of a CAD CSV, which `fromCsv` skips. */
  static constexpr std::string_view kCsvHeader =
      "label,trans_x,trans_y,trans_z,YAxis_x,YAxis_y,YAxis_z,ZAxis_x,ZAxis_y,ZAxis_z";
  /** Appends the CAD CSV row that `fromCsv` reads as the pose `T_Cpf_Sensor` of `label`. */
  static void
  appendCsvRow(std::string& csv, const std::string& label, const Sophus::SE3d& T_Cpf_Sensor);
  /**
   * @brief Construct for Cad extrinsics based on device version, sub type and origin label.
   * @param[in] deviceVersion the device version: {Gen1, Gen2}.
   * @param[in] deviceSubType the device sub type, for Aria it can be "DVT-S" or "DVT-L" based on
   * glass size.
   * @param[in] originSensorLabel the label of the origin (`Device` coordinate frame) sensor,
   * e.g. "camera-slam-left".
   */
  DeviceCadExtrinsics(
      const DeviceVersion& deviceVersion,
      const std::string& deviceSubType,
      const std::string& originSensorLabel);

  [[deprecated(
      "This constructor will be removed in the future. Use the constructor with explicit device version instead: \n DeviceCadExtrinsics(DeviceVersion, deviceSubType, originSensorLabel).")]]
  DeviceCadExtrinsics(const std::string& deviceSubType, const std::string& originSensorLabel)
      : DeviceCadExtrinsics(DeviceVersion::Gen1, deviceSubType, originSensorLabel) {};

  DeviceVersion getDeviceVersion() const {
    return deviceVersion_;
  }
  std::string getDeviceSubType() const {
    return deviceSubType_;
  }
  std::string getOriginSensorLabel() const {
    return originSensorLabel_;
  }

  /**
   * @brief Get the CAD extrinsics value of `T_Device_Sensor`, from a given sensor label. The
   * `Device` is defined by `originSensorLabel` in class constructor.
   */
  std::optional<Sophus::SE3d> getT_Device_Sensor(const std::string& label) const;
  /**
   * @brief returns relative pose between the device frame (defined by
   * `originSensorLabel` in class constructor) and CPF (central pupil frame), where CPF is a virtual
   * coordinate frame defined in CAD model
   */
  Sophus::SE3d getT_Device_Cpf() const;

  /**
   * @brief Get the CAD extrinsics value of `T_Cpf_Sensor` (sensor pose in CPF frame)
   * from a given sensor label. Returns std::nullopt if label is not found.
   */
  std::optional<Sophus::SE3d> getT_Cpf_Sensor(const std::string& label) const;

  /**
   * @brief Get all sensor labels that have CAD extrinsics data.
   */
  std::vector<std::string> getAllLabels() const;

 private:
  DeviceVersion deviceVersion_ = DeviceVersion::NotValid;
  std::string deviceSubType_;
  std::string originSensorLabel_;

  std::unordered_map<std::string, Sophus::SE3d> labelToT_Cpf_Sensor_;
  Sophus::SE3d T_Device_Cpf_;
};

} // namespace projectaria::tools::calibration
