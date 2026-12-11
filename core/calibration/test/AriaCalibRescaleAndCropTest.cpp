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

#include <calibration/loader/AriaCalibRescaleAndCrop.h>
#include <gtest/gtest.h>

#include <stdexcept>

using namespace projectaria::tools::calibration;

TEST(AriaCalibRescaleAndCropTest, Gen2RgbQuarterResolutionIsSupported) {
  const RescaleParam param = getRescaleParam(
      RescaleInput{
          .deviceVersion = DeviceVersion::Gen2,
          .cameraLabel = "camera-rgb",
          .originalResolution = Eigen::Vector2i{4032, 3024},
          .newResolution = Eigen::Vector2i{1008, 756}});
  EXPECT_DOUBLE_EQ(param.scale, 0.25);
  EXPECT_EQ(param.offset, Eigen::Vector2d(0.0, 0.0));
}

TEST(AriaCalibRescaleAndCropTest, UnsupportedRescaleThrows) {
  EXPECT_THROW(
      getRescaleParam(
          RescaleInput{
              .deviceVersion = DeviceVersion::Gen2,
              .cameraLabel = "camera-rgb",
              .originalResolution = Eigen::Vector2i{4032, 3024},
              .newResolution = Eigen::Vector2i{1000, 750}}),
      std::runtime_error);
}
