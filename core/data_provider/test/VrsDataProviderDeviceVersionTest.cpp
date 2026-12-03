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

#include <calibration/CameraConfigBuilder.h>
#include <data_provider/StreamIdLabelMapper.h>
#include <data_provider/VrsDataProvider.h>

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <map>
#include <random>
#include <string>
#include <system_error>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <vrs/utils/FilterCopy.h>

using namespace projectaria::tools::data_provider;
using namespace projectaria::tools::calibration;

#define STRING(x) #x
#define GEN2_STRING(x) std::string(STRING(x)) + "aria_gen2_unit_test_sequence.vrs"

static const std::string ariaGen2TestDataPath = GEN2_STRING(TEST_FOLDER_GEN2);

namespace {

// A device that is not an Aria device, whose calibration names its own sensors.
constexpr const char* kCustomDeviceClass = "TestGlasses";

const std::map<std::string, std::string> kCustomLabels = {
    {"slam-front-left", "camera-a"},
    {"slam-front-right", "camera-b"},
    {"slam-side-left", "camera-c"},
    {"slam-side-right", "camera-d"},
    {"camera-rgb", "camera-e"},
    {"imu-left", "imu-a"},
    {"imu-right", "imu-b"},
};

const std::string kCustomStreamLabels =
    nlohmann::json{
        {"1201-1", "camera-a"},
        {"1201-2", "camera-b"},
        {"1201-3", "camera-c"},
        {"1201-4", "camera-d"},
        {"214-1", "camera-e"},
        {"1202-1", "imu-a"},
        {"1202-2", "imu-b"},
    }
        .dump();

// The Gen2 test recording's calibration as a custom device's: its own class name and labels, and
// the camera configuration that only an Aria device class would otherwise supply. Only the SLAM
// cameras are kept: the recording has the other cameras at a smaller size than their calibration,
// and only the Aria device classes know how to rescale them.
std::string customCalibrationJson() {
  vrs::RecordFileReader reader;
  EXPECT_EQ(reader.openFile(ariaGen2TestDataPath), 0);
  auto json = nlohmann::json::parse(reader.getTag("calib_json"));
  json["DeviceClassInfo"]["DeviceClass"] = kCustomDeviceClass;
  const CameraConfigBuilder gen2Configs(DeviceVersion::Gen2);
  auto slamCameras = nlohmann::json::array();
  for (auto camera : json["CameraCalibrations"]) {
    const auto label = camera["Label"].get<std::string>();
    if (!label.starts_with("slam")) {
      continue;
    }
    const auto config = gen2Configs.getCameraConfigData(label);
    EXPECT_TRUE(config.has_value()) << label;
    camera["ConfigData"] = {
        {"ImageWidth", config->imageWidth},
        {"ImageHeight", config->imageHeight},
        {"MaxSolidAngle", config->maxSolidAngle}};
    if (config->maybeValidRadius.has_value()) {
      camera["ConfigData"]["ValidRadius"] = *config->maybeValidRadius;
    }
    slamCameras.push_back(camera);
  }
  json["CameraCalibrations"] = slamCameras;
  for (const auto* sensors : {"CameraCalibrations", "ImuCalibrations"}) {
    for (auto& sensor : json[sensors]) {
      const auto custom = kCustomLabels.find(sensor["Label"].get<std::string>());
      if (custom != kCustomLabels.end()) {
        sensor["Label"] = custom->second;
      }
    }
  }
  json["OriginSpecification"]["ChildLabel"] =
      kCustomLabels.at(json["OriginSpecification"]["ChildLabel"].get<std::string>());
  return json.dump();
}

// A copy of the Gen2 test recording with `tags` replacing its file tags, in a directory of its own
// that is removed with it.
class TaggedCopy {
 public:
  TaggedCopy(const std::string& name, const std::map<std::string, std::string>& tags) {
    static std::atomic<uint64_t> counter{0};
    static const uint64_t kProcessSalt = std::random_device{}();
    std::error_code error;
    const auto tempDirectory = std::filesystem::temp_directory_path(error);
    EXPECT_FALSE(error) << error.message();
    directory_ = tempDirectory /
        ("device_version_" + std::to_string(kProcessSalt) + "_" +
         std::to_string(counter.fetch_add(1)));
    EXPECT_TRUE(std::filesystem::create_directory(directory_)) << directory_;
    path = (directory_ / (name + ".vrs")).string();
    vrs::utils::FilteredFileReader source(ariaGen2TestDataPath);
    EXPECT_EQ(source.openFile(), 0);
    vrs::utils::CopyOptions options(false);
    options.getTagOverrider().fileTags = tags;
    EXPECT_EQ(vrs::utils::filterCopy(source, path, options), 0);
  }
  TaggedCopy(const TaggedCopy&) = delete;
  TaggedCopy& operator=(const TaggedCopy&) = delete;
  ~TaggedCopy() {
    std::error_code error;
    std::filesystem::remove_all(directory_, error);
  }

  std::string path;

 private:
  std::filesystem::path directory_;
};

} // namespace

TEST(RecordingDeviceVersion, AriaDeviceTypesKeepTheirVersion) {
  EXPECT_EQ(getRecordingDeviceVersion({{"device_type", "Aria"}}), DeviceVersion::Gen1);
  EXPECT_EQ(getRecordingDeviceVersion({{"device_type", "Oatmeal"}}), DeviceVersion::Gen2);
}

TEST(RecordingDeviceVersion, AFileWithoutADeviceTypeIsReadAsGen1) {
  EXPECT_EQ(getRecordingDeviceVersion({}), DeviceVersion::Gen1);
}

TEST(RecordingDeviceVersion, AnUnknownDeviceTypeUsesTheVersionItsCalibrationNames) {
  const std::map<std::string, std::string> tags = {
      {"device_type", kCustomDeviceClass},
      {"calib_json",
       R"({"DeviceClassInfo": {"DeviceClass": "Oatmeal", "BuildVersion": "DVT_SL"}})"},
  };

  EXPECT_EQ(getRecordingDeviceVersion(tags), DeviceVersion::Gen2);
}

TEST(RecordingDeviceVersion, ACalibrationClassThatIsNotAStringIsIgnored) {
  const std::map<std::string, std::string> tags = {
      {"device_type", kCustomDeviceClass},
      {"calib_json", R"({"DeviceClassInfo": {"DeviceClass": 3, "BuildVersion": 2}})"},
  };

  EXPECT_EQ(getRecordingDeviceVersion(tags), DeviceVersion::Gen1);
}

TEST(RecordingDeviceVersion, ACalibrationOfAnotherDeviceHasNoVersion) {
  EXPECT_EQ(
      getRecordingDeviceVersion(
          {{"device_type", kCustomDeviceClass}, {"calib_json", customCalibrationJson()}}),
      DeviceVersion::NotValid);
}

TEST(RecordingDeviceVersion, AStreamLabelsTagDoesNotMakeAnotherDeviceGen2) {
  EXPECT_EQ(
      getRecordingDeviceVersion(
          {{"device_type", kCustomDeviceClass},
           {"calib_json", customCalibrationJson()},
           {"stream_labels", kCustomStreamLabels}}),
      DeviceVersion::NotValid);
}

// Such as the depth and segmentation files of a dataset, which carry no calibration.
TEST(RecordingDeviceVersion, AnUnknownDeviceTypeWithoutACalibrationIsReadAsGen1) {
  EXPECT_EQ(getRecordingDeviceVersion({{"device_type", "Camera"}}), DeviceVersion::Gen1);
}

TEST(VrsDataProvider, AStreamLabelsTagDoesNotRelabelAnAriaRecording) {
  const TaggedCopy copy("gen2_with_stream_labels", {{"stream_labels", kCustomStreamLabels}});

  const auto provider = createVrsDataProvider(copy.path);

  ASSERT_TRUE(provider);
  EXPECT_EQ(provider->getDeviceVersion(), DeviceVersion::Gen2);
  EXPECT_EQ(
      provider->getLabelFromStreamId(vrs::StreamId::fromNumericName("1201-1")), "slam-front-left");
  EXPECT_FALSE(provider->getStreamIdFromLabel("camera-a").has_value());
}

TEST(VrsDataProvider, ARecordingOfAnotherDeviceFailsToOpen) {
  const TaggedCopy copy(
      "another_device_stream_labels",
      {{"device_type", kCustomDeviceClass},
       {"calib_json", customCalibrationJson()},
       {"stream_labels", kCustomStreamLabels}});

  EXPECT_THROW(createVrsDataProvider(copy.path), std::runtime_error);
}

TEST(VrsDataProvider, AnUnknownDeviceTypeWithAGen2CalibrationOpensAsGen2) {
  const TaggedCopy copy(
      "unknown_device_type_gen2_calibration", {{"device_type", kCustomDeviceClass}});

  const auto provider = createVrsDataProvider(copy.path);

  ASSERT_TRUE(provider);
  EXPECT_EQ(provider->getDeviceVersion(), DeviceVersion::Gen2);
  EXPECT_EQ(
      provider->getLabelFromStreamId(vrs::StreamId::fromNumericName("1201-1")), "slam-front-left");
}
