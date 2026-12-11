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

"""Phonotaxis: turn toward the louder of two cardioid microphones pointing left and right.

Each step reads the samples captured since the previous step (16 kHz int16) and measures the power of
the caller's 1.2 kHz beep with a Goertzel filter, so that the e-puck's own motors and the contact
sounds do not steer it.
"""

import math
from array import array
from controller import Robot

RATE = 16000
FREQUENCY = 1200.0
MAX_SPEED = 6.28
NEAR = -34.0  # dBFS: smoothed beep power at which the e-puck stops (about 20 cm from the caller)

robot = Robot()
step = int(robot.getBasicTimeStep()) * 4  # 32 ms
microphones = [robot.getDevice('left microphone'), robot.getDevice('right microphone')]
for microphone in microphones:
    microphone.enable(step)
wheels = [robot.getDevice('left wheel motor'), robot.getDevice('right wheel motor')]
for wheel in wheels:
    wheel.setPosition(float('inf'))
    wheel.setVelocity(0.0)

coefficient = 2.0 * math.cos(2.0 * math.pi * FREQUENCY / RATE)


def tone_power(samples):
    """Mean power of the FREQUENCY component (full scale = 1), Goertzel algorithm."""
    s1 = s2 = 0.0
    for x in samples:
        s0 = x / 32767.0 + coefficient * s1 - s2
        s2 = s1
        s1 = s0
    n = len(samples)
    return (s1 * s1 + s2 * s2 - coefficient * s1 * s2) * 2.0 / (n * n) if n else 0.0


power = [0.0, 0.0]
count = 0
while robot.step(step) != -1:
    for i, microphone in enumerate(microphones):
        data = microphone.getSampleData()
        if data:
            # smooth over a few beeps (the beep lasts 0.2 s every 0.6 s)
            power[i] = 0.9 * power[i] + 0.1 * tone_power(array('h', data))
    total = power[0] + power[1]
    level = 10.0 * math.log10(total) if total > 0.0 else -200.0
    if level < -90.0:  # nothing heard: search by turning on the spot
        left, right = -0.3 * MAX_SPEED, 0.3 * MAX_SPEED
    elif level > NEAR:  # arrived
        left = right = 0.0
    else:
        balance = (power[0] - power[1]) / total  # > 0: the caller is on the left
        turn = 0.8 * MAX_SPEED * balance
        forward = 0.6 * MAX_SPEED * (1.0 - abs(balance))
        left, right = forward - turn, forward + turn
    wheels[0].setVelocity(max(-MAX_SPEED, min(MAX_SPEED, left)))
    wheels[1].setVelocity(max(-MAX_SPEED, min(MAX_SPEED, right)))
    count += 1
    if count % 31 == 0:
        print(f'beep level {level:6.1f} dBFS, left/right {10.0 * math.log10(max(power[0], 1e-30)):6.1f} / '
              f'{10.0 * math.log10(max(power[1], 1e-30)):6.1f} dBFS')
