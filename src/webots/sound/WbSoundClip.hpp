// Copyright 1996-2024 Cyberbotics Ltd.
// Copyright 2026 neuralmimicry (simulated acoustics: PCM kept for the acoustic engine).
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

#ifndef WB_SOUND_CLIP_HPP
#define WB_SOUND_CLIP_HPP

//
// Description: manage a sound buffer
//

#include <QtCore/QString>

#include <list>
#include <utility>
#include <vector>

class QIODevice;

class WbWaveFile;

class WbSoundClip {
public:
  WbSoundClip();
  virtual ~WbSoundClip();
  const QString &filename() const { return mFilename; }
  int side() const { return mSide; }
  double balance() const { return mBalance; }
  void load(const QString &filename, const QString &extension, QIODevice *device = NULL, double balance = 0, int side = 0);
  void load(const WbWaveFile *wave);
  unsigned int openALBuffer() const { return mBuffer; }

  // mono PCM (full scale 1.0) at the native rate, kept for the acoustic simulation, also without an audio device
  const std::vector<float> &samples() const { return mSamples; }
  int sampleRate() const { return mSampleRate; }
  double duration() const { return mSampleRate > 0 ? (double)mSamples.size() / mSampleRate : 0.0; }
  // the same PCM band-limited and resampled to the given rate (computed once per rate)
  const std::vector<float> &samplesAt(int rate) const;

protected:
  QString mFilename;
  unsigned int mBuffer;
  int mSide;  // 0: both sides, -1: left only, 1: right only
  double mBalance;
  std::vector<float> mSamples;
  int mSampleRate;
  mutable std::list<std::pair<int, std::vector<float>>> mResampled;

private:
  void storeSamples(const WbWaveFile *wave);
};

#endif
