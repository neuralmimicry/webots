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

#include "WbSoundClip.hpp"

#include "WbAcousticEngine.hpp"
#include "WbPreferences.hpp"
#include "WbSoundEngine.hpp"
#include "WbWaveFile.hpp"

#include <QtCore/QObject>

#ifdef __APPLE__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <OpenAL/al.h>
#else
#include <AL/al.h>
#endif

WbSoundClip::WbSoundClip() : mBuffer(0), mSide(0), mBalance(0.0), mSampleRate(0) {
}

WbSoundClip::~WbSoundClip() {
  if (mBuffer && WbSoundEngine::openAL())
    alDeleteBuffers(1, &mBuffer);
}

void WbSoundClip::load(const QString &filename, const QString &extension, QIODevice *device, double balance, int side) {
  // the sound is decoded even without an audio device: the acoustic simulation needs its samples
  WbWaveFile wave(filename, device);
  wave.loadFromFile(extension, side);
  if (wave.nChannels() > 1)
    wave.convertToMono(balance);
  mFilename = wave.filename();
  mSide = side;
  mBalance = balance;
  load(&wave);
}

const std::vector<float> &WbSoundClip::samplesAt(int rate) const {
  if (rate == mSampleRate || mSampleRate <= 0)
    return mSamples;
  for (const std::pair<int, std::vector<float>> &resampled : mResampled) {
    if (resampled.first == rate)
      return resampled.second;
  }
  mResampled.push_back(std::make_pair(rate, std::vector<float>()));
  WbAcousticEngine::resample(mSamples, mSampleRate, mResampled.back().second, rate);
  return mResampled.back().second;
}

void WbSoundClip::storeSamples(const WbWaveFile *wave) {
  mSamples.clear();
  mResampled.clear();
  mSampleRate = wave->rate();
  const int channels = wave->nChannels();
  if (channels < 1 || mSampleRate <= 0)
    return;
  if (wave->bitsPerSample() == 16) {
    const qint16 *pcm = wave->buffer();
    const qint64 frames = wave->bufferSize() / channels;
    mSamples.resize(frames);
    for (qint64 i = 0; i < frames; ++i) {
      double v = 0.0;
      for (int c = 0; c < channels; ++c)
        v += pcm[i * channels + c];
      mSamples[i] = (float)(v / (32768.0 * channels));
    }
  } else if (wave->bitsPerSample() == 8) {
    // 8-bit WAVE samples are unsigned
    const quint8 *pcm = reinterpret_cast<const quint8 *>(wave->buffer());
    const qint64 frames = wave->bufferSize() * 2 / channels;
    mSamples.resize(frames);
    for (qint64 i = 0; i < frames; ++i) {
      double v = 0.0;
      for (int c = 0; c < channels; ++c)
        v += pcm[i * channels + c] - 128.0;
      mSamples[i] = (float)(v / (128.0 * channels));
    }
  }
}

void WbSoundClip::load(const WbWaveFile *wave) {
  storeSamples(wave);
  if (!WbSoundEngine::openAL())
    return;

  ALuint buffer = 0;

  try {
    ALenum format = 0;
    if (wave->nChannels() == 1 && wave->bitsPerSample() == 8)
      format = AL_FORMAT_MONO8;
    else if (wave->nChannels() == 1 && wave->bitsPerSample() == 16)
      format = AL_FORMAT_MONO16;
    else if (wave->nChannels() == 2 && wave->bitsPerSample() == 8)
      format = AL_FORMAT_STEREO8;
    else if (wave->nChannels() == 2 && wave->bitsPerSample() == 16)
      format = AL_FORMAT_STEREO16;
    else
      throw QObject::tr("Unknown WAVE format");

    ALsizei rate = wave->rate();
    ALsizei bufferSize = wave->bufferSize() * sizeof(qint16);

    alGenBuffers(1, &buffer);
    alBufferData(buffer, format, wave->buffer(), bufferSize, rate);

  } catch (const QString &e) {
    if (buffer != 0)
      alDeleteBuffers(1, &buffer);

    throw;  // throw up
  }

  // a reload (controller sound file changed) replaces the buffer; the old one is freed if no source uses it any more
  if (mBuffer)
    alDeleteBuffers(1, &mBuffer);
  mBuffer = buffer;
}

#ifdef __APPLE__
#pragma GCC diagnostic pop
#endif
