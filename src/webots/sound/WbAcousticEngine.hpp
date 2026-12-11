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

#ifndef WB_ACOUSTIC_ENGINE_HPP
#define WB_ACOUSTIC_ENGINE_HPP

//
// Description: deterministic simulation of sound propagation from sound sources (speakers, contact sounds, motor
//              sounds, ambient sources, remote sources) to receivers (Microphone devices, web listeners).
//
// The simulation does not use any audio device: it runs headless, block by block at the end of each basic time step,
// and its output only depends on the world, the controllers, the random seed and the basic time step.
//
// Signal chain for a source-receiver pair (see docs/reference/acoustics.md):
//   source PCM (clip, TTS, controller stream) x gain x 10^(soundLevel/20) x 20 uPa x sqrt(2)  -> pressure at 1 m
//   x source directivity x receiver directivity x 1 / max(distance, minDistance)
//   x occlusion (ray casts against the collision geometry) -> one-pole low-pass (air absorption + diffraction)
//   delayed by distance / speedOfSound (fractional delay, so Doppler shift is physical)
//   + first-order image sources on the static surfaces around the receiver (early reflections)
//   + a per-receiver feedback delay network (late reverberation, calibrated in dB relative to the direct sound at 1 m)
//   x 0.7071 x 10^(sensitivity/20) -> receiver output in full-scale units, plus self noise.
//

#include "WbVector3.hpp"

#include <QtCore/QStringList>

#include <cstdint>
#include <unordered_map>
#include <vector>

struct dxGeom;

class WbAcousticBridge;
class WbSoundClip;
class WbSolid;

// polar pattern coefficient a of the first-order pattern g(theta) = a + (1 - a) cos(theta)
namespace WbAcousticPattern {
  double fromName(const QString &name, bool *ok = NULL);
  const QStringList &names();
}  // namespace WbAcousticPattern

// One sound source in the acoustic simulation: a voice (a sound clip or a stream of samples) and a pose.
// Created and owned by WbAcousticEngine. Its history ring keeps the emitted signal long enough for the
// propagation delay to the farthest receiver.
class WbAcousticEmitter {
public:
  // voice control, in simulated time
  void setClip(const WbSoundClip *clip);
  const WbSoundClip *clip() const { return mClip; }
  void play();  // (re)start the clip at the beginning of the next simulation step
  void stop();
  bool isPlaying() const { return mPlaying; }
  void setLooping(bool loop) { mLooping = loop; }
  void setPitch(double pitch) { mPitch = pitch < 0.0 ? 0.0 : pitch; }
  void setGain(double gain) { mGain = gain < 0.0 ? 0.0 : gain; }
  double gain() const { return mGain; }

  // controller sample stream (mono, full scale 1.0), queued contiguously
  void streamSamples(const float *samples, int count, int sampleRate);
  void clearStream();
  int streamQueue() const;  // samples queued and not yet emitted
  bool isStreaming() const { return streamQueue() > 0; }

  // spatial and acoustic properties
  void setPosition(const WbVector3 &position) { mPosition = position; }
  void setDirection(const WbVector3 &direction);
  void setVelocity(const WbVector3 &velocity) { mVelocity = velocity; }
  void setSoundLevel(double dbSpl);  // SPL at 1 m on axis of a full-scale sine at gain 1
  void setPattern(double a) { mPattern = a; }
  void setOwner(const WbSolid *solid) { mOwner = solid; }  // its collision geometry does not occlude this source
  void setExcludedGeoms(dxGeom *g1, dxGeom *g2) {
    mExcludedGeom1 = g1;
    mExcludedGeom2 = g2;
  }
  void setRemote(bool remote) { mRemote = remote; }

  uint64_t id() const { return mId; }
  const WbVector3 &position() const { return mPosition; }

private:
  friend class WbAcousticEngine;
  explicit WbAcousticEmitter(uint64_t id);
  ~WbAcousticEmitter();

  struct History {
    int rate;
    std::vector<float> ring;
    int64_t mask;
    int64_t lastNonZero;
    int64_t written;  // index after the last written sample
  };
  History *history(int rate);
  float voiceSample(double tau, int rate) const;  // emitted sample at tau seconds after the start of the current block
  void advance(double dt);                         // advance the voice state by dt seconds

  uint64_t mId;
  bool mReleased;  // the owner deleted it: kept until its sound has left the history
  bool mRemote;

  const WbSoundClip *mClip;
  bool mPlaying;
  bool mStartPending;
  double mCursor;  // clip position in seconds at the start of the current block
  double mPitch;
  double mGain;
  bool mLooping;

  std::vector<float> mStream;  // stream samples, mStreamPosition indexes into it
  double mStreamPosition;
  int mStreamRate;

  WbVector3 mPosition;
  WbVector3 mDirection;
  WbVector3 mVelocity;
  double mLevelFactor;  // pascals at 1 m per full-scale unit
  double mPattern;
  const WbSolid *mOwner;
  dxGeom *mExcludedGeom1;
  dxGeom *mExcludedGeom2;

  std::vector<History *> mHistories;
};

// One mono receiver: a Microphone device or one channel of a web listener.
class WbAcousticReceiver {
public:
  void setEnabled(bool enabled);
  bool isEnabled() const { return mEnabled; }
  void setPose(const WbVector3 &position, const WbVector3 &axis);
  void setSampleRate(int rate);
  int sampleRate() const { return mSampleRate; }
  void setPattern(double a);
  void setAperture(double aperture) { mAperture = aperture; }  // full cone angle in radians, -1 for no cone
  void setSensitivity(double dbfs);                             // dBFS for 1 Pa rms on axis
  void setSelfNoise(double dbSpl);                              // equivalent input noise, <= 0 disables it
  void setOwner(const WbSolid *solid) { mOwner = solid; }       // its collision geometry does not occlude
  void setSeed(uint64_t seed);

  // rendered samples (full scale 1.0) not yet taken, oldest first
  int pendingCount() const { return (int)mPending.size(); }
  void takePending(std::vector<float> &out);
  void clearPending() { mPending.clear(); }
  int64_t nextSampleIndex() const { return mNextIndex; }  // global index of the next sample to be rendered

private:
  friend class WbAcousticEngine;
  WbAcousticReceiver();
  ~WbAcousticReceiver();

  struct PairState {
    bool initialized;
    double delay;  // samples
    double gain;
    double lowPass;
    double reverbGain;
    int planeCount;
    double planeDelay[6];
    double planeGain[6];
    uint64_t planeKey[6];
  };

  struct Plane {
    WbVector3 point;
    WbVector3 normal;
    uint64_t key;
  };

  class Reverb {
  public:
    Reverb();
    void configure(int rate, double rt60, double levelDb);
    bool isEnabled() const { return mEnabled; }
    void reset();
    void process(const float *in, float *out, int n);

  private:
    bool mEnabled;
    int mRate;
    double mRt60;
    double mLevelDb;
    std::vector<float> mLines[4];
    int mPositions[4];
    float mFeedback[4];
    float mLowPass[4];
    float mDamping;
    float mInputScale;
  };

  double micGain(double cosTheta) const;
  double nextGaussian();

  bool mEnabled;
  WbVector3 mPosition;
  WbVector3 mAxis;
  int mSampleRate;
  double mPattern;
  double mAperture;
  double mSensitivityFactor;  // full-scale units per pascal (peak)
  double mNoiseRms;           // full-scale units
  const WbSolid *mOwner;
  uint64_t mSeed;
  uint64_t mRngState;
  bool mHasSpareGaussian;
  double mSpareGaussian;

  int64_t mNextIndex;
  std::vector<float> mPending;
  std::vector<float> mBlock;
  std::vector<float> mReverbSend;
  std::unordered_map<uint64_t, PairState> mPairs;
  std::vector<Plane> mPlanes;
  Reverb mReverb;
};

class WbAcousticEngine {
public:
  struct Parameters {
    bool enabled = true;
    double speedOfSound = 343.0;           // m/s
    double maxDistance = 50.0;             // m, sources farther away are not rendered
    double minDistance = 0.02;             // m, near-field clamp of the 1/r law
    double airAbsorption = 0.15;           // dB/m at 10 kHz
    bool occlusion = true;                 // ray casts against the collision geometry
    double occlusionAttenuation = 6.0;     // dB per obstacle
    double occlusionCutoff = 1500.0;       // Hz, low-pass cut-off behind one obstacle
    bool reflections = true;               // first-order image sources on static surfaces
    double reflectionCoefficient = 0.7;    // pressure reflection coefficient
    double reflectionRange = 10.0;         // m, distance up to which reflecting surfaces are searched
    double reverberationTime = 0.3;        // s, RT60
    double reverberationLevel = -18.0;     // dB relative to the direct sound at 1 m
    double contactSoundLevel = 80.0;       // dB SPL at 1 m of full-scale contact sounds
    double motorSoundLevel = 55.0;         // dB SPL at 1 m of full-scale motor sounds
    double bridgeLatency = 0.0;            // s, extra delay applied to remote sources (distributed worlds)
  };

  struct Statistics {
    int emitters = 0;
    int receivers = 0;
    int renderedPairs = 0;
    int rayCasts = 0;
    double lastStepMicroseconds = 0.0;
    double totalMicroseconds = 0.0;
    int64_t steps = 0;
    int64_t pairSteps = 0;
  };

  static void setParameters(const Parameters &parameters);
  static const Parameters &parameters();
  static void setRandomSeed(int seed);

  // true when sound has to be simulated: the world switch is on and at least one receiver is enabled
  static bool isActive();

  // called once per basic time step, after the physics step and the solids update
  static void step(double timeMs, double timeStepMs);

  // clear every voice, history and receiver state (world reset or world closed)
  static void reset();
  static void clear();

  static WbAcousticEmitter *createEmitter();
  static void releaseEmitter(WbAcousticEmitter *emitter);
  static WbAcousticReceiver *createReceiver();
  static void destroyReceiver(WbAcousticReceiver *receiver);

  // hook for distributed worlds: see WbAcousticBridge.hpp
  static void setBridge(WbAcousticBridge *bridge);
  static WbAcousticBridge *bridge();

  static const Statistics &statistics();
  static void resetStatistics();

  // band-limited (windowed-sinc) resampling of a whole signal
  static void resample(const std::vector<float> &in, int inRate, std::vector<float> &out, int outRate);

  // global sample index of a simulation time in milliseconds
  static int64_t sampleIndex(double timeMs, int rate);

private:
  static void renderEmitter(WbAcousticEmitter *emitter, int rate, int64_t n0, int count, double t0);
  static void renderReceiver(WbAcousticReceiver *receiver, int64_t n0, int count);
  static void updatePlanes(WbAcousticReceiver *receiver);
  static int occluders(const WbAcousticEmitter *emitter, const WbAcousticReceiver *receiver);
  static void importRemote(double t0, double t1);
  static void exportLocal(double t0, double t1, const std::vector<int> &rates);
  static void purgeEmitters(double timeMs);
};

#endif
