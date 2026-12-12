/*
 * Copyright 2026 neuralmimicry.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Simulated acoustics: a contact sound reaches a microphone. A 0.5 kg ball falls 0.5 m onto the floor
 * (impact at about 319 ms); the ContactProperties bump sound is emitted at the contact point and must
 * reach the microphone, 1 m away, about 2.9 ms later. Before the impact the world is silent. The world
 * keeps the default reflections and reverberation.
 */

#include <math.h>
#include <stdio.h>
#include <webots/microphone.h>
#include <webots/robot.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 32
#define RATE 16000
#define TOTAL 12800  // 800 ms

static float recorded[TOTAL];
static int recordedCount = 0;

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbDeviceTag mic = wb_robot_get_device("microphone");
  wb_microphone_enable(mic, TIME_STEP);

  while (recordedCount < TOTAL && wb_robot_step(TIME_STEP) != -1) {
    const int n = wb_microphone_get_sample_size(mic) / (int)sizeof(float);
    const float *data = (const float *)wb_microphone_get_sample_data(mic);
    for (int k = 0; k < n && recordedCount < TOTAL; ++k)
      recorded[recordedCount++] = data[k];
  }
  ts_assert_int_equal(recordedCount, TOTAL, "The microphone should deliver %d contiguous samples, not %d.", TOTAL,
                      recordedCount);

  int onset = -1;
  double peak = 0.0;
  for (int k = 0; k < TOTAL; ++k) {
    const double v = fabs(recorded[k]);
    if (onset < 0 && v > 1e-6)
      onset = k;
    peak = fmax(peak, v);
  }
  const double fallTime = sqrt(2.0 * 0.5 / 9.81);
  const double arrival = fallTime + 1.0 / 343.0;
  printf("contact sound: onset %.4f s (impact + 1 m of propagation: %.4f s), peak %.4f FS\n", onset / (double)RATE, arrival,
         peak);
  ts_assert_boolean_equal(onset >= 0, "The contact sound did not reach the microphone.");
  ts_assert_double_in_delta(onset / (double)RATE, arrival, 0.012,
                            "The contact sound should arrive at about %.3f s (impact + 1 m / 343 m/s), not %.3f s.", arrival,
                            onset / (double)RATE);
  ts_assert_double_is_bigger(peak, 1e-3, "The contact sound is too weak at 1 m: peak %g FS.", peak);

  ts_send_success();
  return EXIT_SUCCESS;
}
