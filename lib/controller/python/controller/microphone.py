# Copyright 1996-2024 Cyberbotics Ltd.
# Copyright 2026 neuralmimicry (Python wrapper for the Microphone device and Speaker PCM streaming).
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

import ctypes
from .wb import wb
from .sensor import Sensor
from typing import Union


class Microphone(Sensor):
    wb.wb_microphone_get_sample_data.restype = ctypes.POINTER(ctypes.c_ubyte)

    def __init__(self, name: Union[str, int], sampling_period: int = None):
        self._enable = wb.wb_microphone_enable
        self._get_sampling_period = wb.wb_microphone_get_sampling_period
        super().__init__(name, sampling_period)

    def getSampleData(self) -> bytes:
        """Samples captured since the previous delivery: int16 or float32 little endian, per the sampleFormat field.

        Decode with array.array('h', data) / array.array('f', data) or numpy.frombuffer(data, numpy.int16 / numpy.float32).
        """
        size = self.getSampleSize()
        if size <= 0:
            return b''
        return ctypes.string_at(wb.wb_microphone_get_sample_data(self._tag), size)

    def getSampleSize(self) -> int:
        return wb.wb_microphone_get_sample_size(self._tag)
