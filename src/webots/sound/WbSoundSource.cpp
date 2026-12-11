// Copyright 1996-2024 Cyberbotics Ltd.
// Copyright 2026 neuralmimicry (simulated acoustics).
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

#include "WbSoundSource.hpp"

#include "WbAcousticEngine.hpp"
#include "WbSoundClip.hpp"
#include "WbSoundEngine.hpp"
#include "WbVector3.hpp"

#ifdef __APPLE__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include <OpenAL/al.h>
#else
#include <AL/al.h>
#endif

WbSoundSource::WbSoundSource() : mSource(0), mOutputPaused(false), mEmitter(WbAcousticEngine::createEmitter()) {
  if (!WbSoundEngine::openAL())
    return;
  alGenSources(1, &mSource);
  alSourcei(mSource, AL_LOOPING, AL_FALSE);
}

WbSoundSource::~WbSoundSource() {
  // the emitter is kept by the engine until the sound it already emitted has propagated
  WbAcousticEngine::releaseEmitter(mEmitter);
  if (!WbSoundEngine::openAL())
    return;
  alSourceStop(mSource);
  alDeleteSources(1, &mSource);
}

bool WbSoundSource::isPlaying() const {
  return mEmitter->isPlaying();
}

bool WbSoundSource::isStopped() const {
  return !mEmitter->isPlaying();
}

bool WbSoundSource::isPaused() const {
  return mOutputPaused;
}

void WbSoundSource::play() {
  if (mOutputPaused) {
    // resume the output after a simulation pause: the simulated voice continued with the simulation time
    mOutputPaused = false;
    if (!mEmitter->isPlaying())
      mEmitter->play();
  } else
    mEmitter->play();
  if (!WbSoundEngine::openAL())
    return;
  alSourcePlay(mSource);
}

void WbSoundSource::stop() {
  mOutputPaused = false;
  mEmitter->stop();
  if (!WbSoundEngine::openAL())
    return;
  alSourceStop(mSource);
}

void WbSoundSource::pause() {
  // pausing only concerns the audio output: the simulated voice follows the simulation time
  mOutputPaused = mEmitter->isPlaying();
  if (!WbSoundEngine::openAL())
    return;
  alSourcePause(mSource);
}

void WbSoundSource::setLooping(bool loop) {
  mEmitter->setLooping(loop);
  if (!WbSoundEngine::openAL())
    return;
  if (loop)
    alSourcei(mSource, AL_LOOPING, AL_TRUE);
  else
    alSourcei(mSource, AL_LOOPING, AL_FALSE);
}

void WbSoundSource::setSoundClip(const WbSoundClip *clip) {
  mOutputPaused = false;
  mEmitter->setClip(clip);
  if (!WbSoundEngine::openAL() || !clip)
    return;
  alSourcei(mSource, AL_BUFFER, clip->openALBuffer());
}

void WbSoundSource::setPitch(double pitch) {
  mEmitter->setPitch(pitch);
  if (!WbSoundEngine::openAL())
    return;
  alSourcef(mSource, AL_PITCH, pitch);
}

void WbSoundSource::setGain(double gain) {
  mEmitter->setGain(gain);
  if (!WbSoundEngine::openAL())
    return;
  alSourcef(mSource, AL_GAIN, gain);
}

void WbSoundSource::setPosition(const WbVector3 &pos) {
  mEmitter->setPosition(pos);
  if (!WbSoundEngine::openAL())
    return;
  alSource3f(mSource, AL_POSITION, pos.x(), pos.y(), pos.z());
}

void WbSoundSource::setVelocity(const WbVector3 &v) {
  mEmitter->setVelocity(v);
  if (!WbSoundEngine::openAL())
    return;
  alSource3f(mSource, AL_VELOCITY, v.x(), v.y(), v.z());
}

void WbSoundSource::setDirection(const WbVector3 &dir) {
  mEmitter->setDirection(dir);
  if (!WbSoundEngine::openAL())
    return;
  alSource3f(mSource, AL_DIRECTION, dir.x(), dir.y(), dir.z());
}

void WbSoundSource::setSoundLevel(double dbSpl) {
  mEmitter->setSoundLevel(dbSpl);
}

void WbSoundSource::setPattern(double a) {
  mEmitter->setPattern(a);
}

void WbSoundSource::setOwner(const WbSolid *solid) {
  mEmitter->setOwner(solid);
}

#ifdef __APPLE__
#pragma GCC diagnostic pop
#endif
