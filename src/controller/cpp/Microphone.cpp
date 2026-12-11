// Copyright 1996-2024 Cyberbotics Ltd.
// Copyright 2026 neuralmimicry (C++ wrapper for the Microphone device).
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#define WB_ALLOW_MIXING_C_AND_CPP_API
#include <webots/microphone.h>
#include <webots/Microphone.hpp>

using namespace webots;

void Microphone::enable(int samplingPeriod) {
  wb_microphone_enable(getTag(), samplingPeriod);
}

void Microphone::disable() {
  wb_microphone_disable(getTag());
}

int Microphone::getSamplingPeriod() const {
  return wb_microphone_get_sampling_period(getTag());
}

const void *Microphone::getSampleData() const {
  return wb_microphone_get_sample_data(getTag());
}

int Microphone::getSampleSize() const {
  return wb_microphone_get_sample_size(getTag());
}
