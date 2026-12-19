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

#include <optional>

#include "ImageSensorPlayer.h"

#include <vrs/RecordFormat.h>

namespace projectaria::tools::data_provider {

std::optional<projectaria::tools::image::ImageVariant> ImageData::imageVariant() const {
  if (pixelFrame->getSpec().getImageFormat() == vrs::ImageFormat::JPG) {
    std::shared_ptr<vrs::utils::PixelFrame> normalizedFrame;
    pixelFrame->normalizeFrame(normalizedFrame, true);
    if (!normalizedFrame) {
      const_cast<ImageData*>(this)->pixelFrame = nullptr;
    }
    const_cast<ImageData*>(this)->pixelFrame = normalizedFrame;
  }

  if (pixelFrame) {
    return image::fromPixelFrame(pixelFrame);
  } else {
    return std::nullopt;
  }
}

vrs::PixelFormat ImageData::getPixelFormat() const {
  return pixelFrame ? pixelFrame->getPixelFormat() : vrs::PixelFormat::UNDEFINED;
}
uint32_t ImageData::getWidth() const {
  return pixelFrame ? pixelFrame->getWidth() : 0;
}
uint32_t ImageData::getHeight() const {
  return pixelFrame ? pixelFrame->getHeight() : 0;
}
size_t ImageData::getStride() const {
  return pixelFrame ? pixelFrame->getStride() : 0;
}
bool ImageData::isValid() const {
  return pixelFrame != nullptr;
}

} // namespace projectaria::tools::data_provider
