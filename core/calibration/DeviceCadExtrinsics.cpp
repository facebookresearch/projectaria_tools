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

#include <calibration/DeviceCadExtrinsics.h>

#include <cerrno>
#include <clocale>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <istream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

#if defined(__APPLE__)
#include <xlocale.h>
#else
#include <locale.h>
#include <stdlib.h>
#endif

#include <calibration/ConfigFileLoader.h>

#include <fmt/format.h>

#include <logging/Checks.h>
#define DEFAULT_LOG_CHANNEL "DeviceCadExtrinsics"
#include <logging/Log.h>

namespace projectaria::tools::calibration {

namespace {
// helper function for separating a csv line into tokens
std::vector<std::string> tokenize(const std::string& input, char delimiter) {
  std::vector<std::string> tokens;
  std::stringstream stream;
  stream << input;
  std::string token;

  while (std::getline(stream, token, delimiter)) {
    tokens.push_back(token);
  }
  return tokens;
}

// `std::strtod` in the "C" locale, made once, so '.' is the decimal point whatever locale the
// process or another thread installs.
double strtodInCLocale(const char* text, char** end) {
#if defined(_WIN32)
  static const _locale_t cLocale = _create_locale(LC_NUMERIC, "C");
  if (cLocale != nullptr) {
    return _strtod_l(text, end, cLocale);
  }
#else
  static const locale_t cLocale = newlocale(LC_NUMERIC_MASK, "C", nullptr);
  if (cLocale != nullptr) {
    return strtod_l(text, end, cLocale);
  }
#endif
  throw std::runtime_error("Cannot create the C locale to read CAD CSV numbers");
}

// Reads a whole CSV field as a decimal or hexadecimal `std::strtod` number in the "C" locale.
// Surrounding whitespace is allowed. The number must be finite, and a nonzero number must not
// underflow to zero; a subnormal result is kept.
double parseCsvNumber(const std::string& token) {
  const char* begin = token.c_str();
  char* end = nullptr;
  errno = 0;
  const double value = strtodInCLocale(begin, &end);
  const bool underflowsToZero = errno == ERANGE && value == 0.0;
  const std::string_view rest(end, static_cast<size_t>(token.data() + token.size() - end));
  if (end == begin || rest.find_first_not_of(" \t\n\v\f\r") != std::string_view::npos ||
      !std::isfinite(value) || underflowsToZero) {
    throw std::invalid_argument(fmt::format("Invalid number in CAD CSV: '{}'", token));
  }
  return value;
}

// Helper function for parsing a csv line as a <label,SE3d pose>,
// the csv line should have the format of:
//      label, trans_x, trans_y, trans_z, YAxis_x , YAxis_y, YAxis_z, ZAxis_x, ZAxis_y, ZAxis_z
std::optional<std::pair<std::string, Sophus::SE3d>> readSingleCsvLine(const std::string& line) {
  // break csv line into tokens
  std::vector<std::string> tokens = tokenize(line, ',');
  if (tokens.empty()) {
    return {};
  }

  if (tokens.size() != 10) {
    XR_LOGE(
        "Parsing single CSV line failed, expected 10 tokens in line, got {} \n {}",
        tokens.size(),
        line);
    return {};
  }
  std::string label = tokens[0];

  // Parse translation
  const Eigen::Vector3d translation = {
      parseCsvNumber(tokens[1]), parseCsvNumber(tokens[2]), parseCsvNumber(tokens[3])};

  // Parse unit vector Y and Z
  Eigen::Vector3d unitY = {
      parseCsvNumber(tokens[4]), parseCsvNumber(tokens[5]), parseCsvNumber(tokens[6])};
  Eigen::Vector3d unitZ = {
      parseCsvNumber(tokens[7]), parseCsvNumber(tokens[8]), parseCsvNumber(tokens[9])};

  // Normalize unitY and unitZ
  unitY = unitY.normalized();
  unitZ = unitZ.normalized();

  // Construct a SO3 from unitY and unit Z
  static const double eps = 1e-3;
  if (std::abs(unitY.dot(unitZ)) > eps) {
    XR_LOGE("unitY and unitZ vectors are not orthonormal.");
    return {};
  }
  Eigen::Matrix3d rot;
  rot.col(1) = unitY;
  rot.col(2) = unitZ;
  rot.col(0) = rot.col(1).cross(rot.col(2));
  if (rot.determinant() < 0.99) {
    throw std::runtime_error("Rotation matrix determinant must be >= 0.99");
  }

  return std::make_pair(label, Sophus::SE3d(Sophus::makeRotationMatrix(rot), translation));
}

std::unordered_map<std::string, Sophus::SE3d> parseCadExtrinsicsCsv(const std::string& csv) {
  std::istringstream csvStream(csv);

  // Read csv lines into label->pose mapping
  std::unordered_map<std::string, Sophus::SE3d> labelToT_Cpf_Sensor;
  std::string csvLine;
  // Skip first line
  std::getline(csvStream, csvLine);
  while (std::getline(csvStream, csvLine)) {
    const auto maybeLabelAndPose = readSingleCsvLine(csvLine);
    if (!maybeLabelAndPose.has_value()) {
      fmt::print(
          "WARNING: parsing csv line to label and pose has failed, this line will be skipped: \n {}\n",
          csvLine);
      continue;
    }
    labelToT_Cpf_Sensor.emplace(maybeLabelAndPose.value().first, maybeLabelAndPose.value().second);
  }

  return labelToT_Cpf_Sensor;
}

} // namespace

DeviceCadExtrinsics DeviceCadExtrinsics::fromCsv(
    const std::string& csv,
    const std::string& originSensorLabel) {
  DeviceCadExtrinsics cad;
  cad.originSensorLabel_ = originSensorLabel;
  cad.labelToT_Cpf_Sensor_ = parseCadExtrinsicsCsv(csv);
  if (!cad.labelToT_Cpf_Sensor_.empty()) {
    const auto origin = cad.labelToT_Cpf_Sensor_.find(originSensorLabel);
    if (origin == cad.labelToT_Cpf_Sensor_.end()) {
      throw std::invalid_argument("No CAD pose for origin sensor: " + originSensorLabel);
    }
    cad.T_Device_Cpf_ = origin->second.inverse();
  }
  return cad;
}

void DeviceCadExtrinsics::appendCsvRow(
    std::string& csv,
    const std::string& label,
    const Sophus::SE3d& T_Cpf_Sensor) {
  const Eigen::Vector3d t = T_Cpf_Sensor.translation();
  const Eigen::Matrix3d r = T_Cpf_Sensor.rotationMatrix();
  fmt::format_to(
      std::back_inserter(csv),
      "{},{},{},{},{},{},{},{},{},{}\n",
      label,
      t.x(),
      t.y(),
      t.z(),
      r(0, 1),
      r(1, 1),
      r(2, 1),
      r(0, 2),
      r(1, 2),
      r(2, 2));
}

DeviceCadExtrinsics::DeviceCadExtrinsics(
    const DeviceVersion& deviceVersion,
    const std::string& deviceSubType,
    const std::string& originSensorLabel)
    : deviceVersion_(deviceVersion),
      deviceSubType_(deviceSubType),
      originSensorLabel_(originSensorLabel) {
  // First, skip simulated devices on purpose
  const std::unordered_set<std::string> simulatedDeviceSubtypes = {
      "SimulatedDevice", "DtcSimulatedDevice_DVT-S"};
  if (simulatedDeviceSubtypes.find(deviceSubType) != simulatedDeviceSubtypes.end()) {
    fmt::print("WARNING: No CAD available for simulated device\n");
    return;
  }

  // Check that origin sensor label is valid, throw on failure.
  // This is for catching legacy calibration.json files
  // that have the wrong origin label as "ME-defined-CPF".
  if (originSensorLabel != "slam-front-left" && originSensorLabel != "camera-slam-left") {
    const std::string errorMsg = fmt::format(
        "Error: Origin Specification's child label in calibration.json is wrong. It should be the first slam camera label instead of {}",
        originSensorLabel);
    throw std::runtime_error{errorMsg};
  }

  // Load CAD extrinsics from config files
  const auto maybeCsv = deviceVersion == DeviceVersion::Gen2
      ? maybeLoadDeviceCadExtrinsicsCsvAsString(deviceVersion, deviceSubType)
      : loadDeviceCadExtrinsicsCsvAsString(deviceVersion, deviceSubType);
  if (!maybeCsv.has_value()) {
    // A Gen2 build version without a CAD table still loads, so its sensors' factory calibration
    // can be used. T_Device_Cpf is then identity and the CAD lookups return nothing.
    fmt::print(
        "WARNING: No CAD extrinsics for {} build version {}. T_Device_Cpf is identity.\n",
        getName(deviceVersion),
        deviceSubType);
    return;
  }
  labelToT_Cpf_Sensor_ = parseCadExtrinsicsCsv(*maybeCsv);

  // Ensure that origin sensor label is valid
  if (labelToT_Cpf_Sensor_.find(originSensorLabel) == labelToT_Cpf_Sensor_.end()) {
    const std::string error = fmt::format(
        "ERROR: The origin sensor label in DeviceCalibration is wrong. Currently it is {}, however we expect it to be one of the sensors (Specifically, the first slam camera) ",
        originSensorLabel);
    fmt::print("{}\n", error);
    throw std::runtime_error{error};
  }
  // Set T_Device_CPF according to origin sensor label
  T_Device_Cpf_ = labelToT_Cpf_Sensor_.at(originSensorLabel).inverse();
}

std::optional<Sophus::SE3d> DeviceCadExtrinsics::getT_Device_Sensor(
    const std::string& label) const {
  const auto maybePose = labelToT_Cpf_Sensor_.find(label);
  if (maybePose != labelToT_Cpf_Sensor_.end()) {
    return T_Device_Cpf_ * maybePose->second;
  } else {
    return {};
  }
}

Sophus::SE3d DeviceCadExtrinsics::getT_Device_Cpf() const {
  return T_Device_Cpf_;
}

std::optional<Sophus::SE3d> DeviceCadExtrinsics::getT_Cpf_Sensor(const std::string& label) const {
  const auto it = labelToT_Cpf_Sensor_.find(label);
  if (it != labelToT_Cpf_Sensor_.end()) {
    return it->second;
  }
  return std::nullopt;
}

std::vector<std::string> DeviceCadExtrinsics::getAllLabels() const {
  std::vector<std::string> labels;
  labels.reserve(labelToT_Cpf_Sensor_.size());
  for (const auto& [label, _] : labelToT_Cpf_Sensor_) {
    labels.push_back(label);
  }
  return labels;
}

} // namespace projectaria::tools::calibration
