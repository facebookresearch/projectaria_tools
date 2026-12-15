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

#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>

#include <calibration/DeviceVersion.h>
#include <vrs/MultiRecordFileReader.h>
#include <vrs/StreamId.h>

namespace projectaria::tools::data_provider {
class StreamIdLabelMapper {
 public:
  StreamIdLabelMapper() = default;
  explicit StreamIdLabelMapper(const std::map<vrs::StreamId, std::string>& streamIdToLabel);

  /**
   * @brief retrieve the label of a vrs stream from its id.
   * Returns nullopt of the stream id does not exist
   */
  [[nodiscard]] std::optional<std::string> getLabelFromStreamId(
      const vrs::StreamId& streamId) const;
  /**
   * @brief retrieve the ID of a vrs stream from its label.
   * Returns nullopt of the label does not exist
   */
  [[nodiscard]] std::optional<vrs::StreamId> getStreamIdFromLabel(const std::string& label) const;

 private:
  std::map<std::string, vrs::StreamId> labelToStreamId_;
  std::map<vrs::StreamId, std::string> streamIdToLabel_;
};

/**
 * @brief Add default mapping for Aria from streamId to label and update interface to string only
 */
std::shared_ptr<StreamIdLabelMapper> getAriaStreamIdLabelMapper(
    const calibration::DeviceVersion& deviceVersion,
    std::shared_ptr<vrs::MultiRecordFileReader> reader = nullptr);

// Restrict dynamic label discovery to the requested streams when supplied.
std::shared_ptr<StreamIdLabelMapper> getAriaStreamIdLabelMapper(
    const calibration::DeviceVersion& deviceVersion,
    std::shared_ptr<vrs::MultiRecordFileReader> reader,
    const std::set<vrs::StreamId>* selectedStreams);

/**
 * @brief The Aria device version whose stream layout a recording uses, from its VRS file tags.
 * A `device_type` that is not an Aria device uses the version its calibration names, which is
 * NotValid for a device class that is not an Aria device. A file without a `device_type`, or
 * without a calibration that names a device class, is read as Gen1.
 */
calibration::DeviceVersion getRecordingDeviceVersion(
    const std::map<std::string, std::string>& fileTags);

} // namespace projectaria::tools::data_provider
