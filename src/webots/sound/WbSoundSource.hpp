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

#ifndef WB_SOUND_SOURCE_HPP
#define WB_SOUND_SOURCE_HPP

//
// Description: a sound source: its OpenAL source (playback at the main viewpoint, if an audio device exists) and its
//              emitter in the acoustic simulation (WbAcousticEngine), which is the authority for the playing state.
//              The playing state therefore advances with the simulation time and does not depend on an audio device.
//

class WbAcousticEmitter;
class WbSoundClip;
class WbSolid;
class WbVector3;

class WbSoundSource {
public:
  WbSoundSource();
  virtual ~WbSoundSource();

  bool isPlaying() const;  // in simulation time
  bool isStopped() const;
  bool isPaused() const;  // audio output paused because the simulation is paused or in step mode

  void play();
  void stop();
  void pause();

  void setLooping(bool loop);
  void setSoundClip(const WbSoundClip *clip);
  void setPitch(double pitch);
  void setGain(double gain);

  void setPosition(const WbVector3 &pos);
  void setVelocity(const WbVector3 &v);
  void setDirection(const WbVector3 &dir);

  // acoustic simulation
  void setSoundLevel(double dbSpl);  // SPL at 1 m on axis of a full-scale sine at gain 1
  void setPattern(double a);         // polar pattern coefficient
  void setOwner(const WbSolid *solid);
  WbAcousticEmitter *emitter() const { return mEmitter; }

private:
  unsigned int mSource;
  bool mOutputPaused;
  WbAcousticEmitter *mEmitter;
};

#endif
