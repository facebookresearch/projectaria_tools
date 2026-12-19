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

file(
  GLOB_RECURSE
  header_files
  *.h
)

# The data types the players return, and the players that need no decoding
# library (on-device machine perception and neural band)
set(player_types_sources
  EyeGazePlayer.cpp
  HandPosePlayer.cpp
  NeuralBandBatchPlayer.cpp
  VioHighFrequencyPlayer.cpp
  VioPlayer.cpp)
add_library(player_types ${player_types_sources} ${header_files})
target_link_libraries(player_types
  PUBLIC
  vrslib
  vrs_utils
  Eigen3::Eigen
  Sophus::Sophus
  image
  hand_tracking
  neural_band_emg_calibration
  neural_band_imu_calibration
  INTERFACE
  data_layout
  PRIVATE
  json_io)
target_include_directories(player_types PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

# ImageData's member functions, without the players' decoding libraries
add_library(image_data ImageData.cpp)
target_link_libraries(image_data PUBLIC player_types)

# players library
file(
  GLOB_RECURSE
  source_files
  *.cpp
)
list(REMOVE_ITEM source_files ${CMAKE_CURRENT_SOURCE_DIR}/ImageData.cpp)
foreach(source ${player_types_sources})
  list(REMOVE_ITEM source_files ${CMAKE_CURRENT_SOURCE_DIR}/${source})
endforeach()

add_library(players ${source_files})
target_link_libraries(players
  PUBLIC
  image_data
  player_types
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
