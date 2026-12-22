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
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <clocale>
#include <exception>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>

using namespace projectaria::tools::calibration;

namespace {

const std::string kHeader =
    "label,trans_x,trans_y,trans_z,YAxis_x,YAxis_y,YAxis_z,ZAxis_x,ZAxis_y,ZAxis_z\n";
// The translation (3, -0.25, 16) and the identity rotation, in decimal and hexadecimal fields.
const std::string kMixedNotationRow = "cam,0x1.8p1,-2.5e-1, 0x10 ,0,0x1p0,0,0,0,1.0\r\n";

std::string csvWithTranslationX(const std::string& field) {
  std::string csv = kHeader;
  csv.append("cam,").append(field).append(",0,0,0,1,0,0,0,1\n");
  return csv;
}

Eigen::Vector3d translationOfCam(const std::string& csv) {
  const auto T_Cpf_Cam = DeviceCadExtrinsics::fromCsv(csv, "cam").getT_Cpf_Sensor("cam");
  EXPECT_TRUE(T_Cpf_Cam.has_value());
  return T_Cpf_Cam.value_or(Sophus::SE3d{}).translation();
}

struct RestoreNumericLocale {
  std::string name = std::setlocale(LC_NUMERIC, nullptr);
  ~RestoreNumericLocale() {
    std::setlocale(LC_NUMERIC, name.c_str());
  }
};

// Sets LC_NUMERIC to an installed locale whose decimal point is a comma and returns its name, or
// returns nullptr if there is none.
const char* setCommaDecimalNumericLocale() {
  for (const char* name : std::array{"de_DE.UTF-8", "de_DE.utf8", "en_DK.UTF-8", "en_DK.utf8"}) {
    if (std::setlocale(LC_NUMERIC, name) != nullptr &&
        std::string(std::localeconv()->decimal_point) == ",") {
      return name;
    }
  }
  return nullptr;
}

} // namespace

TEST(DeviceCadExtrinsicsTest, ADefaultInitializedCadHasNoDeviceVersion) {
  // A CAD declared without an initializer, built in storage that holds no zero byte.
  alignas(DeviceCadExtrinsics) std::array<unsigned char, sizeof(DeviceCadExtrinsics)> storage{};
  storage.fill(0xff);
  const auto* cad = ::new (storage.data()) DeviceCadExtrinsics;

  EXPECT_EQ(cad->getDeviceVersion(), DeviceVersion::NotValid);
  cad->~DeviceCadExtrinsics();
}

TEST(DeviceCadExtrinsicsTest, FromCsvReadsDecimalAndHexadecimalNumbers) {
  EXPECT_EQ(translationOfCam(kHeader + kMixedNotationRow), Eigen::Vector3d(3.0, -0.25, 16.0));
}

TEST(DeviceCadExtrinsicsTest, FromCsvReadsTheRowThatAppendCsvRowWrites) {
  // A quarter turn about z and an offset.
  Eigen::Matrix3d rotation;
  rotation << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0;
  const Sophus::SE3d T_Cpf_Cam(rotation, Eigen::Vector3d(0.03, 0.02, -0.01));
  std::string csv{DeviceCadExtrinsics::kCsvHeader};
  csv += '\n';
  DeviceCadExtrinsics::appendCsvRow(csv, "cam", T_Cpf_Cam);

  const auto readT_Cpf_Cam = DeviceCadExtrinsics::fromCsv(csv, "cam").getT_Cpf_Sensor("cam");

  ASSERT_TRUE(readT_Cpf_Cam.has_value());
  EXPECT_TRUE(readT_Cpf_Cam->matrix().isApprox(T_Cpf_Cam.matrix(), 1e-12))
      << readT_Cpf_Cam->matrix();
}

TEST(DeviceCadExtrinsicsTest, FromCsvRejectsTrailingCharacters) {
  for (const std::string field : {"1.5abc", "0x1p0x", "1 2"}) {
    EXPECT_THROW(
        DeviceCadExtrinsics::fromCsv(csvWithTranslationX(field), "cam"), std::invalid_argument)
        << field;
  }
}

TEST(DeviceCadExtrinsicsTest, FromCsvRejectsNonFiniteNumbers) {
  for (const std::string field : {"inf", "nan", "1e400"}) {
    EXPECT_THROW(
        DeviceCadExtrinsics::fromCsv(csvWithTranslationX(field), "cam"), std::invalid_argument)
        << field;
  }
}

TEST(DeviceCadExtrinsicsTest, FromCsvRejectsNonzeroNumbersThatUnderflowToZero) {
  for (const std::string field : {"1e-400", "-2e-324", "0x1p-1100"}) {
    EXPECT_THROW(
        DeviceCadExtrinsics::fromCsv(csvWithTranslationX(field), "cam"), std::invalid_argument)
        << field;
  }
}

TEST(DeviceCadExtrinsicsTest, FromCsvKeepsZeroAndSubnormalNumbers) {
  constexpr double kDenormMin = std::numeric_limits<double>::denorm_min();
  EXPECT_EQ(translationOfCam(csvWithTranslationX("0e-400")).x(), 0.0);
  EXPECT_EQ(translationOfCam(csvWithTranslationX("3e-324")).x(), kDenormMin);
  EXPECT_EQ(translationOfCam(csvWithTranslationX("-0x1p-1074")).x(), -kDenormMin);
}

TEST(DeviceCadExtrinsicsTest, FromCsvReadsDotDecimalsInACommaDecimalLocale) {
  const RestoreNumericLocale restoreNumericLocale;
  if (setCommaDecimalNumericLocale() == nullptr) {
    GTEST_SKIP() << "no comma-decimal locale is installed";
  }

  EXPECT_EQ(translationOfCam(kHeader + kMixedNotationRow), Eigen::Vector3d(3.0, -0.25, 16.0));
}

TEST(DeviceCadExtrinsicsTest, FromCsvReadsDotDecimalsWhileAnotherThreadSwitchesTheLocale) {
  const RestoreNumericLocale restoreNumericLocale;
  const char* commaLocale = setCommaDecimalNumericLocale();
  if (commaLocale == nullptr) {
    GTEST_SKIP() << "no comma-decimal locale is installed";
  }

  std::atomic<bool> done{false};
  std::atomic<int> switches{0};
  std::thread switcher([&done, &switches, commaLocale] {
    while (!done) {
      std::setlocale(LC_NUMERIC, "C");
      std::setlocale(LC_NUMERIC, commaLocale);
      ++switches;
    }
  });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
  while (switches == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  // Parse at least 2000 times, and until the locale has switched 1000 times while parsing.
  const int switchesBeforeParsing = switches;
  int parses = 0;
  int failures = 0;
  while ((parses < 2000 || switches - switchesBeforeParsing < 1000) &&
         std::chrono::steady_clock::now() < deadline) {
    try {
      if (translationOfCam(kHeader + kMixedNotationRow) != Eigen::Vector3d(3.0, -0.25, 16.0)) {
        ++failures;
      }
    } catch (const std::exception&) {
      ++failures;
    }
    ++parses;
  }
  const int switchesWhileParsing = switches - switchesBeforeParsing;
  done = true;
  switcher.join();

  EXPECT_GT(switchesBeforeParsing, 0);
  EXPECT_GE(switchesWhileParsing, 1000);
  EXPECT_GE(parses, 2000);
  EXPECT_EQ(failures, 0);
}
