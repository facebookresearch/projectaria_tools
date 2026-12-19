# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# ImageData's member functions, without the players' decoding libraries
add_library(image_data ImageData.cpp)
target_link_libraries(image_data
  PUBLIC
  vrslib
  vrs_utils
  image
  data_layout)
target_include_directories(image_data PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# players library
file(
  GLOB_RECURSE
  source_files
  *.cpp
)
list(REMOVE_ITEM source_files ${CMAKE_CURRENT_SOURCE_DIR}/ImageData.cpp)
file(
  GLOB_RECURSE
  header_files
  *.h
)

add_library(players ${source_files} ${header_files})
target_link_libraries(players
  PUBLIC
  image_data
  vrslib
  vrs_utils
  vrs_utils_xprs
  Eigen3::Eigen
  Sophus::Sophus
  image
  hand_tracking
  neural_band_emg_calibration
  neural_band_imu_calibration
  INTERFACE
  data_layout
  PRIVATE
  json_io
  Ocean::Ocean
  Opus::opus)
target_include_directories(players PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
