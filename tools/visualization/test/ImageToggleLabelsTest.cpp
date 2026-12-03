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

#include "ImageToggleLabels.h"

#include <gtest/gtest.h>

#include <string>
#include <vector>

using projectaria::tools::viz::getImageToggleLabels;

namespace {
const std::vector<std::string> kGen2Labels = {
    "camera-rgb",
    "slam-front-left",
    "slam-front-right",
    "slam-side-left",
    "slam-side-right",
    "camera-et-left",
    "camera-et-right"};
} // namespace

TEST(ImageToggleLabelsTest, AnAriaGen2FileKeepsTheKnownLabelsInTheirOrder) {
  const std::vector<std::string> fileLabels = {
      "camera-et-left", "slam-front-left", "camera-rgb", "slam-side-right"};

  EXPECT_EQ(getImageToggleLabels(kGen2Labels, fileLabels), kGen2Labels);
}

TEST(ImageToggleLabelsTest, CamerasWithOtherLabelsGetTogglesAfterTheKnownLabels) {
  const std::vector<std::string> fileLabels = {"cam0", "cam1", "cam2", "cam3", "cam6", "cam7"};

  std::vector<std::string> expected = kGen2Labels;
  expected.insert(expected.end(), fileLabels.begin(), fileLabels.end());
  EXPECT_EQ(getImageToggleLabels(kGen2Labels, fileLabels), expected);
}

TEST(ImageToggleLabelsTest, ADeviceWithNoKnownLabelsGetsATogglePerCamera) {
  const std::vector<std::string> fileLabels = {"cam1", "cam0"};

  EXPECT_EQ(getImageToggleLabels({}, fileLabels), fileLabels);
}
