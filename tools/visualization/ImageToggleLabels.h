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

#include <algorithm>
#include <string>
#include <vector>

namespace projectaria::tools::viz {

// Labels of the cameras that get an on/off toggle: `knownLabels` in their order, then every other
// label in `cameraLabels`, so that each camera stream of the file has a toggle.
inline std::vector<std::string> getImageToggleLabels(
    const std::vector<std::string>& knownLabels,
    const std::vector<std::string>& cameraLabels) {
  std::vector<std::string> labels = knownLabels;
  for (const auto& label : cameraLabels) {
    if (std::ranges::find(labels, label) == labels.end()) {
      labels.push_back(label);
    }
  }
  return labels;
}

} // namespace projectaria::tools::viz
