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
 * Simulated acoustics: propagation delay, distance law, absolute level, occlusion, self-hearing and
 * the Speaker PCM stream. The robot's own Speaker (omnidirectional, soundLevel 85 dB SPL at 1 m) emits
 * an impulse at t = 0, then a 500 Hz full-scale sine from t = 256 ms; its own float32 microphones at
 * 0.1, 1, 2 and 4 m along +x, plus two at 2 m with a wall in front of one of them, record everything.
 * The world disables air absorption, reflections and reverberation so that the direct path is measured.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <webots/microphone.h>
#include <webots/robot.h>
#include <webots/speaker.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 32
#define RATE 16000
#define SPEED_OF_SOUND 343.0
#define SINE_START 4096  // sample index of t = 256 ms
#define SINE_LENGTH 6400
#define SINE_FREQUENCY 500.0
#define TOTAL 12288  // 768 ms
#define N_MICS 6

static const char *names[N_MICS] = {"self", "m1", "m2", "m4", "open", "occluded"};
static const double distances[N_MICS] = {0.1, 1.0, 2.0, 4.0, 2.0, 2.0};
static float recorded[N_MICS][TOTAL];
static int recordedCount[N_MICS];

static void record(WbDeviceTag *mics) {
  for (int i = 0; i < N_MICS; ++i) {
    const int bytes = wb_microphone_get_sample_size(mics[i]);
    const float *data = (const float *)wb_microphone_get_sample_data(mics[i]);
    const int n = bytes / (int)sizeof(float);
    for (int k = 0; k < n && recordedCount[i] < TOTAL; ++k)
      recorded[i][recordedCount[i]++] = data[k];
  }
}

// position of the largest absolute sample in [from, to), refined by a parabola through its neighbours
static double peak_position(const float *x, int from, int to) {
  int best = from;
  for (int k = from; k < to; ++k) {
    if (fabsf(x[k]) > fabsf(x[best]))
      best = k;
  }
  if (best <= from || best >= to - 1)
    return best;
  const double a = fabsf(x[best - 1]), b = fabsf(x[best]), c = fabsf(x[best + 1]);
  const double denominator = a - 2.0 * b + c;
  return denominator != 0.0 ? best + 0.5 * (a - c) / denominator : best;
}

static double rms(const float *x, int from, int to) {
  double sum = 0.0;
  for (int k = from; k < to; ++k)
    sum += (double)x[k] * x[k];
  return sqrt(sum / (to - from));
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbDeviceTag speaker = wb_robot_get_device("speaker");
  WbDeviceTag mics[N_MICS];
  for (int i = 0; i < N_MICS; ++i) {
    mics[i] = wb_robot_get_device(names[i]);
    wb_microphone_enable(mics[i], TIME_STEP);
  }

  // an impulse at t = 0 (the step that carries it starts its emission)
  const float impulse = 1.0f;
  wb_speaker_stream_samples(speaker, &impulse, 1, RATE);
  ts_assert_int_equal(wb_speaker_get_stream_queue(speaker), 1, "One sample should be queued before the first step.");

  static float sine[SINE_LENGTH];
  for (int k = 0; k < SINE_LENGTH; ++k)
    sine[k] = (float)sin(2.0 * M_PI * SINE_FREQUENCY * k / RATE);

  int step = 0;
  while (wb_robot_step(TIME_STEP) != -1) {
    ++step;
    record(mics);
    if (step == 1)
      ts_assert_int_equal(wb_speaker_get_stream_queue(speaker), 0, "The impulse should have been emitted after one step.");
    if (step == 8) {  // t = 256 ms
      wb_speaker_stream_samples(speaker, sine, SINE_LENGTH, RATE);
      ts_assert_int_equal(wb_speaker_get_stream_queue(speaker), SINE_LENGTH, "The sine should be queued.");
    }
    if (step == 9)
      ts_assert_int_equal(wb_speaker_get_stream_queue(speaker), SINE_LENGTH - RATE * TIME_STEP / 1000,
                          "One step of the sine should have been emitted.");
    if (recordedCount[N_MICS - 1] >= TOTAL)
      break;
  }

  for (int i = 0; i < N_MICS; ++i)
    ts_assert_int_equal(recordedCount[i], TOTAL, "Microphone '%s' should deliver %d contiguous samples, not %d.", names[i],
                        TOTAL, recordedCount[i]);

  // digest of every recorded sample: identical across runs (determinism)
  unsigned long long digest = 1469598103934665603ULL;
  for (int i = 0; i < N_MICS; ++i) {
    const unsigned char *bytes = (const unsigned char *)recorded[i];
    for (size_t k = 0; k < sizeof(recorded[i]); ++k) {
      digest ^= bytes[k];
      digest *= 1099511628211ULL;
    }
  }
  printf("acoustics digest: %016llx\n", digest);

  // the impulse: delay = distance / 343 m/s (fractional-delay interpolation keeps the sub-sample part)
  for (int i = 0; i < 4; ++i) {
    const double expected = distances[i] * RATE / SPEED_OF_SOUND;
    const double measured = peak_position(recorded[i], 0, SINE_START);
    printf("impulse at %s (%.1f m): %.2f samples (expected %.2f)\n", names[i], distances[i], measured, expected);
    ts_assert_double_in_delta(measured, expected, 0.6, "Wrong propagation delay to microphone '%s': %g samples instead of %g.",
                              names[i], measured, expected);
  }
  // nothing arrives before the direct sound
  for (int i = 1; i < 4; ++i) {
    const int arrival = (int)floor(distances[i] * RATE / SPEED_OF_SOUND) - 2;
    double early = 0.0;
    for (int k = 0; k < arrival; ++k)
      early = fmax(early, fabsf(recorded[i][k]));
    ts_assert_double_in_delta(early, 0.0, 1e-7, "Microphone '%s' heard the impulse before it could arrive (%g).", names[i],
                              early);
  }

  // the sine: absolute level and 1/r law (steady state, after every arrival and before the end)
  const int from = SINE_START + 800, to = SINE_START + SINE_LENGTH - 100;
  double level[N_MICS];
  for (int i = 0; i < N_MICS; ++i)
    level[i] = 20.0 * log10(rms(recorded[i], from, to) * M_SQRT2);  // dBFS (AES17: a full-scale sine is 0 dBFS)
  // 85 dB SPL at 1 m for a full-scale sine (0.356 Pa rms), sensitivity -26 dBFS for 1 Pa rms: -34.98 dBFS at 1 m
  const double expected1m = 20.0 * log10(2e-5 * pow(10.0, 85.0 / 20.0) * pow(10.0, -26.0 / 20.0));
  for (int i = 0; i < 4; ++i) {
    const double expected = expected1m - 20.0 * log10(distances[i]);
    printf("level at %s (%.1f m): %.2f dBFS (expected %.2f)\n", names[i], distances[i], level[i], expected);
    ts_assert_double_in_delta(level[i], expected, 0.3, "Wrong level at microphone '%s': %g dBFS instead of %g.", names[i],
                              level[i], expected);
  }
  ts_assert_double_in_delta(level[1] - level[2], 6.02, 0.2, "Doubling the distance should cost 6 dB (%g).",
                            level[1] - level[2]);
  ts_assert_double_in_delta(level[1] - level[3], 12.04, 0.2, "Four times the distance should cost 12 dB (%g).",
                            level[1] - level[3]);

  // occlusion: one wall = 6 dB plus a 1500 Hz low-pass (0.46 dB at 500 Hz)
  const double occlusion = level[4] - level[5];
  printf("occlusion: open %.2f dBFS, behind the wall %.2f dBFS, attenuation %.2f dB\n", level[4], level[5], occlusion);
  ts_assert_double_in_delta(level[4], expected1m - 20.0 * log10(2.0), 0.3, "Wrong level at the open microphone (%g dBFS).",
                            level[4]);
  ts_assert_double_in_delta(occlusion, 6.46, 0.5, "The wall should attenuate by about 6.5 dB at 500 Hz, not %g dB.", occlusion);

  ts_send_success();
  return EXIT_SUCCESS;
}
