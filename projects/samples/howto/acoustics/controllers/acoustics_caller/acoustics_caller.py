# Copyright 2026 neuralmimicry.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Streams a beep pattern through the Speaker, one controller step of PCM per step (Speaker PCM stream API)."""

import math
from array import array
from controller import Robot

RATE = 16000          # Hz, same as the microphones: no resampling
FREQUENCY = 1200.0    # Hz
BEEP = 0.2            # s
PERIOD = 0.6          # s
RAMP = 0.01           # s, fade in and out (no clicks)

robot = Robot()
step = int(robot.getBasicTimeStep()) * 4  # 32 ms
speaker = robot.getDevice('speaker')
samplesPerStep = RATE * step // 1000
n = 0  # index of the next sample to generate
while robot.step(step) != -1:
    # keep at most two steps queued: one step of latency, no gap
    if speaker.getStreamQueue() >= 2 * samplesPerStep:
        continue
    block = array('f', bytes(4 * samplesPerStep))
    for k in range(samplesPerStep):
        t = ((n + k) / RATE) % PERIOD
        if t < BEEP:
            envelope = min(1.0, t / RAMP, (BEEP - t) / RAMP)
            block[k] = 0.8 * envelope * math.sin(2.0 * math.pi * FREQUENCY * (n + k) / RATE)
    speaker.streamSamples(block, RATE)
    n += samplesPerStep
