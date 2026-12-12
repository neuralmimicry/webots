// Copyright 1996-2026 Cyberbotics Ltd.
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

#include "WbAcousticEngine.hpp"

#include "WbAcousticBridge.hpp"
#include "WbOdeContext.hpp"
#include "WbOdeGeomData.hpp"
#include "WbSoundClip.hpp"

#include <ode/ode.h>

#include <QtCore/QtGlobal>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

static const long long int WEBOTS_GEOM_MAGIC_NUMBER = 0x7765626F7473LL;
static const double MICROPASCAL_20 = 2e-5;
static const double MAX_PENDING_SECONDS = 10.0;
static const double MAX_STREAM_SECONDS = 10.0;
static const int MAX_OCCLUDERS = 4;
static const double SURFACE_TOLERANCE = 0.01;  // m, hits this close to an end point are ignored

static WbAcousticEngine::Parameters gParameters;
static WbAcousticEngine::Statistics gStatistics;
static std::vector<WbAcousticEmitter *> gEmitters;
static std::vector<WbAcousticReceiver *> gReceivers;
static std::unordered_map<uint64_t, WbAcousticEmitter *> gRemoteEmitters;
static std::unordered_map<uint64_t, double> gRemoteLastSeen;
static uint64_t gNextEmitterId = 1;
static int gSeed = 0;
static WbAcousticBridge *gBridge = NULL;
static dGeomID gRay = NULL;
static double gLastTimeStep = 32.0;  // ms
static bool gProfile = false;
static double gNextProfileReport = 10000.0;

// ---------------------------------------------------------------------------------------------------------------------
// helpers

namespace {
  inline uint64_t splitMix64(uint64_t &state) {
    uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  // Catmull-Rom interpolation of x at fractional position pos, zero outside [0, n) unless wrap
  inline double cubic(const float *x, int64_t n, double pos, bool wrap) {
    const double fl = std::floor(pos);
    const int64_t i = (int64_t)fl;
    const double f = pos - fl;
    double v[4];
    for (int k = 0; k < 4; ++k) {
      int64_t j = i - 1 + k;
      if (j < 0 || j >= n) {
        if (wrap && n > 0) {
          j %= n;
          if (j < 0)
            j += n;
        } else {
          v[k] = 0.0;
          continue;
        }
      }
      v[k] = x[j];
    }
    if (f == 0.0)
      return v[1];
    return v[1] + 0.5 * f *
                    (v[2] - v[0] + f * (2.0 * v[0] - 5.0 * v[1] + 4.0 * v[2] - v[3] + f * (3.0 * (v[1] - v[2]) + v[3] - v[0])));
  }

  double besselI0(double x) {
    double sum = 1.0, term = 1.0;
    const double y = 0.25 * x * x;
    for (int k = 1; k < 100; ++k) {
      term *= y / (double(k) * double(k));
      sum += term;
      if (term < 1e-14 * sum)
        break;
    }
    return sum;
  }

  inline double clampUnit(double x) {
    return x < -1.0 ? -1.0 : (x > 1.0 ? 1.0 : x);
  }

  bool pointInsideGeom(dGeomID g, const WbVector3 &p) {
    switch (dGeomGetClass(g)) {
      case dSphereClass:
        return dGeomSpherePointDepth(g, p.x(), p.y(), p.z()) > 0.0;
      case dBoxClass:
        return dGeomBoxPointDepth(g, p.x(), p.y(), p.z()) > 0.0;
      case dCapsuleClass:
        return dGeomCapsulePointDepth(g, p.x(), p.y(), p.z()) > 0.0;
      case dPlaneClass:
        return dGeomPlanePointDepth(g, p.x(), p.y(), p.z()) > 0.0;
      case dCylinderClass: {
        dReal radius, length;
        dGeomCylinderGetParams(g, &radius, &length);
        const dReal *c = dGeomGetPosition(g);
        const dReal *r = dGeomGetRotation(g);  // 3x4 row-major
        const double dx = p.x() - c[0], dy = p.y() - c[1], dz = p.z() - c[2];
        // local coordinates: transpose of the rotation
        const double lx = r[0] * dx + r[4] * dy + r[8] * dz;
        const double ly = r[1] * dx + r[5] * dy + r[9] * dz;
        const double lz = r[2] * dx + r[6] * dy + r[10] * dz;
        return std::fabs(lz) < 0.5 * length && lx * lx + ly * ly < radius * radius;
      }
      default:
        return false;  // meshes, height fields: never treated as enclosing an end point
    }
  }

  struct RayQuery {
    dGeomID ray;
    const WbSolid *excludedSolid1;
    const WbSolid *excludedSolid2;
    dGeomID excludedGeom1;
    dGeomID excludedGeom2;
    bool staticOnly;  // only geoms without a body (reflection probes)
    bool nearestOnly;
    double length;
    WbVector3 from;
    WbVector3 to;
    // results
    int count;
    const void *owners[MAX_OCCLUDERS];
    bool hasNearest;
    dContactGeom nearest;
  };

  void rayCallback(void *data, dGeomID o1, dGeomID o2) {
    if (dGeomIsSpace(o1) || dGeomIsSpace(o2)) {
      dSpaceCollide2(o1, o2, data, rayCallback);
      return;
    }
    RayQuery *q = static_cast<RayQuery *>(data);
    const dGeomID g = (o1 == q->ray) ? o2 : o1;
    if (g == q->ray || dGeomGetClass(g) == dRayClass || g == q->excludedGeom1 || g == q->excludedGeom2)
      return;
    if (!dGeomIsEnabled(g))
      return;
    const WbOdeGeomData *gd = static_cast<const WbOdeGeomData *>(dGeomGetData(g));
    const bool webotsGeom = gd && gd->magicNumber() == WEBOTS_GEOM_MAGIC_NUMBER;
    if (webotsGeom) {
      if (gd->fluid())
        return;
      if (gd->solid() && (gd->solid() == q->excludedSolid1 || gd->solid() == q->excludedSolid2))
        return;
    }
    if (q->staticOnly && dGeomGetBody(g))
      return;
    if (q->nearestOnly) {
      dContactGeom c;
      if (dCollide(q->ray, g, 1, &c, sizeof(dContactGeom)) <= 0)
        return;
      if (c.depth < SURFACE_TOLERANCE)
        return;
      if (!q->hasNearest || c.depth < q->nearest.depth) {
        q->nearest = c;
        q->hasNearest = true;
      }
      return;
    }
    if (q->count >= MAX_OCCLUDERS)
      return;
    const void *owner = webotsGeom && gd->solid() ? static_cast<const void *>(gd->solid()) : static_cast<const void *>(g);
    for (int i = 0; i < q->count; ++i) {
      if (q->owners[i] == owner)
        return;
    }
    dContactGeom contacts[4];
    const int n = dCollide(q->ray, g, 4, contacts, sizeof(dContactGeom));
    bool blocks = false;
    for (int i = 0; i < n; ++i) {
      if (contacts[i].depth > SURFACE_TOLERANCE && contacts[i].depth < q->length - SURFACE_TOLERANCE) {
        blocks = true;
        break;
      }
    }
    if (!blocks || pointInsideGeom(g, q->from) || pointInsideGeom(g, q->to))
      return;
    q->owners[q->count++] = owner;
  }

  dGeomID ray() {
    if (!gRay) {
      gRay = dCreateRay(0, 1.0);
      dGeomRaySetClosestHit(gRay, 1);
    }
    return gRay;
  }

  void castRay(RayQuery &q) {
    const WbOdeContext *context = WbOdeContext::instance();
    if (!context || !context->space())
      return;
    const WbVector3 d = q.to - q.from;
    q.length = d.length();
    if (q.length < 1e-6)
      return;
    q.ray = ray();
    dGeomRaySetLength(q.ray, q.length);
    dGeomRaySet(q.ray, q.from.x(), q.from.y(), q.from.z(), d.x(), d.y(), d.z());
    dSpaceCollide2(q.ray, reinterpret_cast<dGeomID>(context->space()), &q, rayCallback);
    ++gStatistics.rayCasts;
  }

  int64_t nextPowerOfTwo(int64_t v) {
    int64_t p = 1;
    while (p < v)
      p <<= 1;
    return p;
  }

  int64_t historyLength(int rate) {
    const double maxDelay = gParameters.maxDistance / gParameters.speedOfSound + gParameters.bridgeLatency;
    const double block = std::max(gLastTimeStep, 1.0) * 0.001 * rate;
    return nextPowerOfTwo((int64_t)std::ceil(maxDelay * rate + 2.0 * block + 16.0));
  }

  inline double ringRead(const std::vector<float> &ring, int64_t mask, int64_t written, double pos) {
    const double fl = std::floor(pos);
    const int64_t i = (int64_t)fl;
    const double f = pos - fl;
    const int64_t size = mask + 1;
    double v[4];
    for (int k = 0; k < 4; ++k) {
      const int64_t j = i - 1 + k;
      v[k] = (j < 0 || j >= written || j <= written - size) ? 0.0 : ring[j & mask];
    }
    if (f == 0.0)
      return v[1];
    return v[1] + 0.5 * f *
                    (v[2] - v[0] + f * (2.0 * v[0] - 5.0 * v[1] + 4.0 * v[2] - v[3] + f * (3.0 * (v[1] - v[2]) + v[3] - v[0])));
  }

  inline double onePoleCoefficient(double cutoff, int rate) {
    if (cutoff >= 0.45 * rate)
      return 1.0;
    return 1.0 - std::exp(-2.0 * M_PI * cutoff / rate);
  }
}  // namespace

// ---------------------------------------------------------------------------------------------------------------------
// polar patterns

double WbAcousticPattern::fromName(const QString &name, bool *ok) {
  if (ok)
    *ok = true;
  if (name == "omnidirectional")
    return 1.0;
  if (name == "subcardioid")
    return 0.7;
  if (name == "cardioid")
    return 0.5;
  if (name == "supercardioid")
    return 0.366;
  if (name == "hypercardioid")
    return 0.25;
  if (name == "figure-eight")
    return 0.0;
  if (ok)
    *ok = false;
  return 1.0;
}

const QStringList &WbAcousticPattern::names() {
  static const QStringList list = QStringList() << "omnidirectional"
                                                << "subcardioid"
                                                << "cardioid"
                                                << "supercardioid"
                                                << "hypercardioid"
                                                << "figure-eight";
  return list;
}

// ---------------------------------------------------------------------------------------------------------------------
// emitter

WbAcousticEmitter::WbAcousticEmitter(uint64_t id) :
  mId(id),
  mReleased(false),
  mRemote(false),
  mClip(NULL),
  mPlaying(false),
  mStartPending(false),
  mCursor(0.0),
  mPitch(1.0),
  mGain(1.0),
  mLooping(false),
  mStreamPosition(0.0),
  mStreamRate(0),
  mDirection(1.0, 0.0, 0.0),
  mLevelFactor(0.0),
  mPattern(1.0),
  mOwner(NULL),
  mExcludedGeom1(NULL),
  mExcludedGeom2(NULL) {
  setSoundLevel(85.0);
}

WbAcousticEmitter::~WbAcousticEmitter() {
  for (History *h : mHistories)
    delete h;
}

void WbAcousticEmitter::setClip(const WbSoundClip *clip) {
  mClip = clip;
  mPlaying = false;
  mCursor = 0.0;
}

void WbAcousticEmitter::play() {
  mPlaying = mClip != NULL;
  mCursor = 0.0;
}

void WbAcousticEmitter::stop() {
  mPlaying = false;
  mCursor = 0.0;
}

void WbAcousticEmitter::streamSamples(const float *samples, int count, int sampleRate) {
  if (count <= 0 || sampleRate <= 0)
    return;
  if (sampleRate != mStreamRate) {
    mStream.clear();
    mStreamPosition = 0.0;
    mStreamRate = sampleRate;
  }
  const int64_t maxQueue = (int64_t)(MAX_STREAM_SECONDS * sampleRate);
  int64_t queued = streamQueue();
  if (queued + count > maxQueue)
    count = (int)std::max<int64_t>(0, maxQueue - queued);
  mStream.insert(mStream.end(), samples, samples + count);
}

void WbAcousticEmitter::clearStream() {
  mStream.clear();
  mStreamPosition = 0.0;
}

int WbAcousticEmitter::streamQueue() const {
  const double remaining = (double)mStream.size() - mStreamPosition;
  return remaining > 0.0 ? (int)std::ceil(remaining - 1e-9) : 0;
}

void WbAcousticEmitter::setDirection(const WbVector3 &direction) {
  const double l = direction.length();
  mDirection = l > 1e-9 ? direction / l : WbVector3(1.0, 0.0, 0.0);
}

void WbAcousticEmitter::setSoundLevel(double dbSpl) {
  mLevelFactor = MICROPASCAL_20 * std::pow(10.0, dbSpl / 20.0) * M_SQRT2;
}

WbAcousticEmitter::History *WbAcousticEmitter::history(int rate) {
  for (History *h : mHistories) {
    if (h->rate == rate)
      return h;
  }
  History *h = new History;
  h->rate = rate;
  const int64_t length = historyLength(rate);
  h->ring.assign(length, 0.0f);
  h->mask = length - 1;
  h->lastNonZero = std::numeric_limits<int64_t>::min() / 2;
  h->written = std::numeric_limits<int64_t>::min() / 2;
  mHistories.push_back(h);
  return h;
}

float WbAcousticEmitter::voiceSample(double tau, int rate) const {
  double v = 0.0;
  if (mPlaying && mClip) {
    double c = mCursor + mPitch * tau;
    const double duration = mClip->duration();
    if (c >= 0.0 && duration > 0.0) {
      if (c >= duration)
        c = mLooping ? std::fmod(c, duration) : -1.0;
      if (c >= 0.0) {
        const std::vector<float> &pcm = mClip->samplesAt(rate);
        v = mGain * cubic(pcm.data(), (int64_t)pcm.size(), c * rate, mLooping);
      }
    }
  }
  if (mStreamRate > 0 && !mStream.empty()) {
    const double p = mStreamPosition + mStreamRate * tau;
    if (p >= 0.0 && p < (double)mStream.size())
      v += cubic(mStream.data(), (int64_t)mStream.size(), p, false);
  }
  return (float)(v * mLevelFactor);
}

void WbAcousticEmitter::advance(double dt) {
  if (mPlaying) {
    if (!mClip)
      mPlaying = false;
    else {
      mCursor += mPitch * dt;
      const double duration = mClip->duration();
      if (mCursor >= duration) {
        if (mLooping && duration > 0.0)
          mCursor = std::fmod(mCursor, duration);
        else {
          mPlaying = false;
          mCursor = 0.0;
        }
      }
    }
  }
  if (mStreamRate > 0 && !mStream.empty()) {
    mStreamPosition += mStreamRate * dt;
    if (mStreamPosition > (double)mStream.size())
      mStreamPosition = (double)mStream.size();
    // keep 4 consumed samples for the interpolation of the next block
    const int64_t drop = (int64_t)std::floor(mStreamPosition) - 4;
    if (drop > 4096 || (drop > 0 && drop == (int64_t)mStream.size() - 4)) {
      mStream.erase(mStream.begin(), mStream.begin() + drop);
      mStreamPosition -= drop;
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// receiver

WbAcousticReceiver::WbAcousticReceiver() :
  mEnabled(false),
  mAxis(1.0, 0.0, 0.0),
  mSampleRate(16000),
  mPattern(1.0),
  mAperture(-1.0),
  mSensitivityFactor(0.0),
  mNoiseRms(0.0),
  mOwner(NULL),
  mSeed(0),
  mRngState(0),
  mHasSpareGaussian(false),
  mSpareGaussian(0.0),
  mNextIndex(std::numeric_limits<int64_t>::min()) {
  setSensitivity(-26.0);
}

WbAcousticReceiver::~WbAcousticReceiver() {
}

void WbAcousticReceiver::setEnabled(bool enabled) {
  if (enabled == mEnabled)
    return;
  mEnabled = enabled;
  mPending.clear();
  mPairs.clear();
  mReverb.reset();
  mNextIndex = std::numeric_limits<int64_t>::min();
}

void WbAcousticReceiver::setPose(const WbVector3 &position, const WbVector3 &axis) {
  mPosition = position;
  const double l = axis.length();
  mAxis = l > 1e-9 ? axis / l : WbVector3(1.0, 0.0, 0.0);
}

void WbAcousticReceiver::setSampleRate(int rate) {
  rate = qBound(8000, rate, 96000);
  if (rate == mSampleRate)
    return;
  mSampleRate = rate;
  mPending.clear();
  mPairs.clear();
  mReverb.reset();
  mNextIndex = std::numeric_limits<int64_t>::min();
}

void WbAcousticReceiver::setPattern(double a) {
  mPattern = qBound(0.0, a, 1.0);
}

void WbAcousticReceiver::setSensitivity(double dbfs) {
  mSensitivityFactor = M_SQRT1_2 * std::pow(10.0, dbfs / 20.0);
}

void WbAcousticReceiver::setSelfNoise(double dbSpl) {
  mNoiseRms = dbSpl > 0.0 ? MICROPASCAL_20 * std::pow(10.0, dbSpl / 20.0) * M_SQRT2 * mSensitivityFactor : 0.0;
}

void WbAcousticReceiver::setSeed(uint64_t seed) {
  mSeed = seed;
  mRngState = seed;
  mHasSpareGaussian = false;
}

void WbAcousticReceiver::takePending(std::vector<float> &out) {
  out.swap(mPending);
  mPending.clear();
}

double WbAcousticReceiver::micGain(double cosTheta) const {
  if (mAperture > 0.0) {
    const double theta = std::acos(clampUnit(cosTheta));
    if (theta > 0.5 * mAperture)
      return 0.0;
  }
  return mPattern + (1.0 - mPattern) * cosTheta;
}

double WbAcousticReceiver::nextGaussian() {
  if (mHasSpareGaussian) {
    mHasSpareGaussian = false;
    return mSpareGaussian;
  }
  const double u1 = ((splitMix64(mRngState) >> 11) + 1.0) * (1.0 / 9007199254740993.0);  // (0, 1]
  const double u2 = (splitMix64(mRngState) >> 11) * (1.0 / 9007199254740992.0);
  const double r = std::sqrt(-2.0 * std::log(u1));
  mSpareGaussian = r * std::sin(2.0 * M_PI * u2);
  mHasSpareGaussian = true;
  return r * std::cos(2.0 * M_PI * u2);
}

// late reverberation: 4-line feedback delay network with a Householder matrix and damping, calibrated so that the
// energy of its response to a unit impulse is 10^(level/10) times the energy of the unit impulse
WbAcousticReceiver::Reverb::Reverb() :
  mEnabled(false),
  mRate(0),
  mRt60(0.0),
  mLevelDb(-200.0),
  mDamping(1.0f),
  mInputScale(0.0f) {
  for (int i = 0; i < 4; ++i) {
    mPositions[i] = 0;
    mFeedback[i] = 0.0f;
    mLowPass[i] = 0.0f;
  }
}

void WbAcousticReceiver::Reverb::configure(int rate, double rt60, double levelDb) {
  const bool enabled = rt60 > 0.01 && levelDb > -100.0;
  if (enabled == mEnabled && rate == mRate && rt60 == mRt60 && levelDb == mLevelDb)
    return;
  mEnabled = enabled;
  mRate = rate;
  mRt60 = rt60;
  mLevelDb = levelDb;
  if (!mEnabled) {
    for (int i = 0; i < 4; ++i)
      mLines[i].clear();
    return;
  }
  static const double lengthsMs[4] = {29.7, 37.1, 41.1, 43.7};
  for (int i = 0; i < 4; ++i) {
    const int length = std::max(2, (int)std::lround(lengthsMs[i] * 0.001 * rate));
    mLines[i].assign(length, 0.0f);
    mFeedback[i] = (float)std::pow(10.0, -3.0 * length / (rate * rt60));
  }
  mDamping = (float)onePoleCoefficient(6000.0, rate);
  // calibration with a unit impulse
  mInputScale = 1.0f;
  reset();
  const int n = (int)std::ceil(std::min(rt60, 5.0) * 1.5 * rate) + 1;
  std::vector<float> in(n, 0.0f), out(n, 0.0f);
  in[0] = 1.0f;
  process(in.data(), out.data(), n);
  double energy = 0.0;
  for (int i = 0; i < n; ++i)
    energy += (double)out[i] * out[i];
  mInputScale = energy > 0.0 ? (float)(std::pow(10.0, levelDb / 20.0) / std::sqrt(energy)) : 0.0f;
  reset();
}

void WbAcousticReceiver::Reverb::reset() {
  for (int i = 0; i < 4; ++i) {
    std::fill(mLines[i].begin(), mLines[i].end(), 0.0f);
    mPositions[i] = 0;
    mLowPass[i] = 0.0f;
  }
}

void WbAcousticReceiver::Reverb::process(const float *in, float *out, int n) {
  if (!mEnabled)
    return;
  for (int k = 0; k < n; ++k) {
    float s[4];
    for (int i = 0; i < 4; ++i) {
      const float d = mLines[i][mPositions[i]];
      mLowPass[i] += mDamping * (d - mLowPass[i]);
      s[i] = mLowPass[i];
    }
    out[k] += 0.5f * (s[0] - s[1] + s[2] - s[3]);
    const float half = 0.5f * (s[0] + s[1] + s[2] + s[3]);
    const float x = mInputScale * in[k];
    for (int i = 0; i < 4; ++i) {
      mLines[i][mPositions[i]] = mFeedback[i] * (s[i] - half) + x;
      if (++mPositions[i] >= (int)mLines[i].size())
        mPositions[i] = 0;
    }
  }
}

// ---------------------------------------------------------------------------------------------------------------------
// engine

void WbAcousticEngine::setParameters(const Parameters &parameters) {
  const bool historiesChanged = parameters.maxDistance != gParameters.maxDistance ||
                                parameters.speedOfSound != gParameters.speedOfSound ||
                                parameters.bridgeLatency != gParameters.bridgeLatency;
  gParameters = parameters;
  gParameters.speedOfSound = std::max(1.0, gParameters.speedOfSound);
  gParameters.maxDistance = std::max(0.1, gParameters.maxDistance);
  gParameters.minDistance = qBound(1e-4, gParameters.minDistance, gParameters.maxDistance);
  if (historiesChanged) {
    for (WbAcousticEmitter *e : gEmitters) {
      for (WbAcousticEmitter::History *h : e->mHistories)
        delete h;
      e->mHistories.clear();
    }
    for (WbAcousticReceiver *r : gReceivers)
      r->mPairs.clear();
  }
}

const WbAcousticEngine::Parameters &WbAcousticEngine::parameters() {
  return gParameters;
}

void WbAcousticEngine::setRandomSeed(int seed) {
  gSeed = seed;
}

bool WbAcousticEngine::isActive() {
  if (!gParameters.enabled)
    return false;
  for (const WbAcousticReceiver *r : gReceivers) {
    if (r->mEnabled)
      return true;
  }
  return false;
}

int64_t WbAcousticEngine::sampleIndex(double timeMs, int rate) {
  return (int64_t)std::floor(timeMs * 0.001 * rate + 1e-6);
}

WbAcousticEmitter *WbAcousticEngine::createEmitter() {
  WbAcousticEmitter *e = new WbAcousticEmitter(gNextEmitterId++);
  gEmitters.push_back(e);
  return e;
}

void WbAcousticEngine::releaseEmitter(WbAcousticEmitter *emitter) {
  if (!emitter)
    return;
  if (std::find(gEmitters.begin(), gEmitters.end(), emitter) == gEmitters.end())
    return;  // already deleted by clear()
  // a one-shot clip rings out (e.g. a contact sound outlives its contact), loops and streams stop
  emitter->mReleased = true;
  if (emitter->mLooping)
    emitter->mPlaying = false;
  emitter->clearStream();
}

WbAcousticReceiver *WbAcousticEngine::createReceiver() {
  WbAcousticReceiver *r = new WbAcousticReceiver();
  gReceivers.push_back(r);
  return r;
}

void WbAcousticEngine::destroyReceiver(WbAcousticReceiver *receiver) {
  std::vector<WbAcousticReceiver *>::iterator it = std::find(gReceivers.begin(), gReceivers.end(), receiver);
  if (it == gReceivers.end())
    return;
  gReceivers.erase(it);
  delete receiver;
}

void WbAcousticEngine::setBridge(WbAcousticBridge *bridge) {
  gBridge = bridge;
}

WbAcousticBridge *WbAcousticEngine::bridge() {
  return gBridge;
}

const WbAcousticEngine::Statistics &WbAcousticEngine::statistics() {
  return gStatistics;
}

void WbAcousticEngine::resetStatistics() {
  gStatistics = Statistics();
}

void WbAcousticEngine::reset() {
  // keep the emitters (their owners still exist) but silence them and forget the past
  std::vector<WbAcousticEmitter *> kept;
  for (WbAcousticEmitter *e : gEmitters) {
    if (e->mReleased || e->mRemote) {
      delete e;
      continue;
    }
    e->mPlaying = false;
    e->mCursor = 0.0;
    e->clearStream();
    for (WbAcousticEmitter::History *h : e->mHistories)
      delete h;
    e->mHistories.clear();
    kept.push_back(e);
  }
  gEmitters.swap(kept);
  gRemoteEmitters.clear();
  gRemoteLastSeen.clear();
  for (WbAcousticReceiver *r : gReceivers) {
    r->mPending.clear();
    r->mPairs.clear();
    r->mPlanes.clear();
    r->mReverb.reset();
    r->mNextIndex = std::numeric_limits<int64_t>::min();
    r->setSeed(r->mSeed);
  }
  gNextProfileReport = 10000.0;
}

void WbAcousticEngine::clear() {
  for (WbAcousticEmitter *e : gEmitters)
    delete e;
  gEmitters.clear();
  gRemoteEmitters.clear();
  gRemoteLastSeen.clear();
  // receivers are owned by their devices which destroy them
  for (WbAcousticReceiver *r : gReceivers) {
    r->mPending.clear();
    r->mPairs.clear();
    r->mPlanes.clear();
  }
  if (gRay) {
    dGeomDestroy(gRay);
    gRay = NULL;
  }
  if (gProfile && gStatistics.pairSteps > 0)
    fprintf(stderr, "acoustics: %lld steps, %lld pair-steps, %.1f us/step, %.2f us/pair-step\n", (long long)gStatistics.steps,
            (long long)gStatistics.pairSteps, gStatistics.totalMicroseconds / std::max<int64_t>(1, gStatistics.steps),
            gStatistics.totalMicroseconds / gStatistics.pairSteps);
  gStatistics = Statistics();
  gNextProfileReport = 10000.0;
}

void WbAcousticEngine::resample(const std::vector<float> &in, int inRate, std::vector<float> &out, int outRate) {
  if (inRate == outRate || in.empty() || inRate <= 0 || outRate <= 0) {
    out = in;
    return;
  }
  const double ratio = (double)outRate / inRate;
  const double cutoff = 0.5 * std::min(1.0, ratio) * 0.95;  // cycles per input sample
  const double zeroCrossings = 16.0;
  const double halfWidth = zeroCrossings / (2.0 * cutoff);  // input samples
  const double beta = 8.0;
  const double i0beta = besselI0(beta);
  // kernel table over [0, halfWidth], 256 entries per input sample
  const int resolution = 256;
  const int tableSize = (int)std::ceil(halfWidth * resolution) + 2;
  std::vector<double> table(tableSize);
  for (int i = 0; i < tableSize; ++i) {
    const double x = (double)i / resolution;
    const double u = x / halfWidth;
    const double window = u >= 1.0 ? 0.0 : besselI0(beta * std::sqrt(1.0 - u * u)) / i0beta;
    const double arg = 2.0 * cutoff * x;
    const double sinc = arg == 0.0 ? 1.0 : std::sin(M_PI * arg) / (M_PI * arg);
    table[i] = 2.0 * cutoff * sinc * window;
  }
  const int64_t n = (int64_t)in.size();
  const int64_t outLength = (int64_t)std::floor(n * ratio);
  out.assign(outLength, 0.0f);
  for (int64_t j = 0; j < outLength; ++j) {
    const double pos = j / ratio;
    const int64_t lo = std::max<int64_t>(0, (int64_t)std::ceil(pos - halfWidth));
    const int64_t hi = std::min<int64_t>(n - 1, (int64_t)std::floor(pos + halfWidth));
    double acc = 0.0;
    for (int64_t i = lo; i <= hi; ++i) {
      const double t = std::fabs(i - pos) * resolution;
      const int ti = (int)t;
      if (ti + 1 >= tableSize)
        continue;
      const double ft = t - ti;
      acc += in[i] * (table[ti] + ft * (table[ti + 1] - table[ti]));
    }
    out[j] = (float)acc;
  }
}

void WbAcousticEngine::renderEmitter(WbAcousticEmitter *e, int rate, int64_t n0, int count, double t0) {
  WbAcousticEmitter::History *h = e->history(rate);
  const int64_t size = h->mask + 1;
  // fill a gap since the last block (receiver rate just enabled) with silence
  if (h->written != n0) {
    if (n0 < h->written || n0 - h->written >= size)
      std::fill(h->ring.begin(), h->ring.end(), 0.0f);
    else {
      for (int64_t m = h->written; m < n0; ++m)
        h->ring[m & h->mask] = 0.0f;
    }
    h->written = n0;
  }
  const bool sounding = e->mPlaying || e->isStreaming();
  if (!sounding) {
    // the ring is already silent once a whole ring length has passed since the last sound
    if (n0 - h->lastNonZero > size) {
      h->written = n0 + count;
      return;
    }
    for (int k = 0; k < count; ++k)
      h->ring[(n0 + k) & h->mask] = 0.0f;
    h->written = n0 + count;
    return;
  }
  const double blockStart = t0 * 0.001;
  for (int k = 0; k < count; ++k) {
    const int64_t m = n0 + k;
    const double tau = (double)m / rate - blockStart;
    const float v = e->voiceSample(tau, rate);
    h->ring[m & h->mask] = v;
    if (v != 0.0f)
      h->lastNonZero = m;
  }
  h->written = n0 + count;
}

void WbAcousticEngine::updatePlanes(WbAcousticReceiver *r) {
  r->mPlanes.clear();
  if (!gParameters.reflections || gParameters.reflectionCoefficient <= 0.0 || gParameters.reflectionRange <= 0.0)
    return;
  static const WbVector3 directions[6] = {WbVector3(1, 0, 0),  WbVector3(-1, 0, 0), WbVector3(0, 1, 0),
                                          WbVector3(0, -1, 0), WbVector3(0, 0, 1),  WbVector3(0, 0, -1)};
  for (int i = 0; i < 6; ++i) {
    RayQuery q;
    q.excludedSolid1 = r->mOwner;
    q.excludedSolid2 = NULL;
    q.excludedGeom1 = NULL;
    q.excludedGeom2 = NULL;
    q.staticOnly = true;
    q.nearestOnly = true;
    q.from = r->mPosition;
    q.to = r->mPosition + directions[i] * gParameters.reflectionRange;
    q.count = 0;
    q.hasNearest = false;
    castRay(q);
    if (!q.hasNearest)
      continue;
    WbVector3 normal(q.nearest.normal[0], q.nearest.normal[1], q.nearest.normal[2]);
    const double l = normal.length();
    if (l < 1e-6)
      continue;
    normal /= l;
    const WbVector3 point(q.nearest.pos[0], q.nearest.pos[1], q.nearest.pos[2]);
    const double offset = normal.dot(point);
    bool duplicate = false;
    for (const WbAcousticReceiver::Plane &p : r->mPlanes) {
      if (std::fabs(p.normal.dot(normal)) > 0.99 && std::fabs(std::fabs(p.normal.dot(point)) - std::fabs(offset)) < 0.05) {
        duplicate = true;
        break;
      }
    }
    if (duplicate)
      continue;
    WbAcousticReceiver::Plane plane;
    plane.point = point;
    plane.normal = normal;
    // identify a plane across steps by its orientation and offset (5 cm, 0.02 rad resolution)
    const int64_t kx = std::lround(normal.x() * 50.0), ky = std::lround(normal.y() * 50.0), kz = std::lround(normal.z() * 50.0);
    const int64_t ko = std::lround(offset * 20.0);
    plane.key = (uint64_t)((kx & 0xFF) | ((ky & 0xFF) << 8) | ((kz & 0xFF) << 16) | ((ko & 0xFFFFFF) << 24)) + 1;
    r->mPlanes.push_back(plane);
  }
}

int WbAcousticEngine::occluders(const WbAcousticEmitter *e, const WbAcousticReceiver *r) {
  RayQuery q;
  q.excludedSolid1 = r->mOwner;
  q.excludedSolid2 = e->mOwner;
  q.excludedGeom1 = e->mExcludedGeom1;
  q.excludedGeom2 = e->mExcludedGeom2;
  q.staticOnly = false;
  q.nearestOnly = false;
  q.from = r->mPosition;
  q.to = e->mPosition;
  q.count = 0;
  q.hasNearest = false;
  castRay(q);
  return q.count;
}

void WbAcousticEngine::renderReceiver(WbAcousticReceiver *r, int64_t n0, int count) {
  const int rate = r->mSampleRate;
  if (r->mNextIndex != n0) {
    r->mPairs.clear();
    r->mReverb.reset();
  }
  r->mBlock.assign(count, 0.0f);
  r->mReverbSend.assign(count, 0.0f);
  float *out = r->mBlock.data();
  float *send = r->mReverbSend.data();
  r->mReverb.configure(rate, gParameters.reverberationTime, gParameters.reverberationLevel);
  const bool reverb = r->mReverb.isEnabled();

  const double samplesPerMeter = rate / gParameters.speedOfSound;
  const double maxDelay = gParameters.maxDistance * samplesPerMeter + gParameters.bridgeLatency * rate;
  const double minDistance = gParameters.minDistance;
  const double diffuse = std::sqrt(r->mPattern * r->mPattern + (1.0 - r->mPattern) * (1.0 - r->mPattern) / 3.0);
  const double inverseCount = 1.0 / count;

  for (WbAcousticEmitter *e : gEmitters) {
    WbAcousticEmitter::History *h = NULL;
    for (WbAcousticEmitter::History *candidate : e->mHistories) {
      if (candidate->rate == rate) {
        h = candidate;
        break;
      }
    }
    if (!h || h->lastNonZero < n0 - maxDelay - 8) {
      r->mPairs.erase(e->mId);
      continue;
    }
    const WbVector3 toSource = e->mPosition - r->mPosition;
    const double d = toSource.length();
    if (d > gParameters.maxDistance) {
      r->mPairs.erase(e->mId);
      continue;
    }
    ++gStatistics.renderedPairs;
    ++gStatistics.pairSteps;
    const WbVector3 arrival = d > 1e-9 ? toSource / d : r->mAxis;  // from the receiver toward the source

    // direct path
    const double sourceDirectivity = e->mPattern + (1.0 - e->mPattern) * e->mDirection.dot(-arrival);
    const int obstacles = (gParameters.occlusion && d > 2.0 * minDistance) ? occluders(e, r) : 0;
    const double occlusionGain = obstacles > 0 ? std::pow(10.0, -gParameters.occlusionAttenuation * obstacles / 20.0) : 1.0;
    const double gain =
      r->mSensitivityFactor * sourceDirectivity * r->micGain(r->mAxis.dot(arrival)) * occlusionGain / std::max(d, minDistance);
    const double delay = d * samplesPerMeter;
    double cutoff2 = 0.0;  // 1 / fc^2
    const double absorptionDb = gParameters.airAbsorption * d;
    if (absorptionDb > 0.001) {
      const double fc = 10000.0 / std::sqrt(std::pow(10.0, absorptionDb / 10.0) - 1.0);
      cutoff2 += 1.0 / (fc * fc);
    }
    if (obstacles > 0) {
      const double fc = gParameters.occlusionCutoff / obstacles;
      cutoff2 += 1.0 / (fc * fc);
    }
    const double lowPass = cutoff2 > 0.0 ? onePoleCoefficient(1.0 / std::sqrt(cutoff2), rate) : 1.0;
    const double fade = d > 0.8 * gParameters.maxDistance ?
                          0.5 + 0.5 * std::cos(M_PI * (d - 0.8 * gParameters.maxDistance) / (0.2 * gParameters.maxDistance)) :
                          1.0;
    const double reverbGain = reverb ? r->mSensitivityFactor * diffuse * fade : 0.0;

    WbAcousticReceiver::PairState &ps = r->mPairs[e->mId];
    if (!ps.initialized) {
      ps.initialized = true;
      ps.delay = delay;
      ps.gain = gain;
      ps.lowPass = 0.0;
      ps.reverbGain = reverbGain;
      ps.planeCount = 0;
    }
    double startDelay = ps.delay;
    if (std::fabs(delay - startDelay) > 0.5 * count)
      startDelay = delay;  // teleport: no pitch sweep
    const double delayStep = (delay - startDelay) * inverseCount;
    const double gainStep = (gain - ps.gain) * inverseCount;
    const double reverbStep = (reverbGain - ps.reverbGain) * inverseCount;
    double lp = ps.lowPass;
    for (int k = 0; k < count; ++k) {
      const double dk = startDelay + delayStep * (k + 1);
      const double x = ringRead(h->ring, h->mask, h->written, (double)(n0 + k) - dk);
      if (lowPass < 1.0) {
        lp += lowPass * (x - lp);
        out[k] += (float)((ps.gain + gainStep * (k + 1)) * lp);
      } else
        out[k] += (float)((ps.gain + gainStep * (k + 1)) * x);
      if (reverb)
        send[k] += (float)((ps.reverbGain + reverbStep * (k + 1)) * x);
    }
    ps.lowPass = lp;
    ps.delay = delay;
    ps.gain = gain;
    ps.reverbGain = reverbGain;

    // early reflections: first-order image sources on the planes around the receiver
    int planeCount = 0;
    double planeDelay[6], planeGain[6];
    uint64_t planeKey[6];
    for (const WbAcousticReceiver::Plane &plane : r->mPlanes) {
      const double sourceSide = (e->mPosition - plane.point).dot(plane.normal);
      const double receiverSide = (r->mPosition - plane.point).dot(plane.normal);
      if (sourceSide * receiverSide <= 1e-6)
        continue;  // not on the same side of the surface
      const WbVector3 image = e->mPosition - plane.normal * (2.0 * sourceSide);
      const WbVector3 toImage = image - r->mPosition;
      const double length = toImage.length();
      if (length > gParameters.maxDistance || length < 1e-9)
        continue;
      const WbVector3 arrivalR = toImage / length;
      WbVector3 departure = -arrivalR;  // from the image toward the receiver, mirrored back
      departure -= plane.normal * (2.0 * departure.dot(plane.normal));
      const double directivity = e->mPattern + (1.0 - e->mPattern) * e->mDirection.dot(departure);
      const double g = r->mSensitivityFactor * gParameters.reflectionCoefficient * directivity *
                       r->micGain(r->mAxis.dot(arrivalR)) / std::max(length, minDistance);
      const double dl = length * samplesPerMeter;
      double g0 = g, d0 = dl;
      for (int j = 0; j < ps.planeCount; ++j) {
        if (ps.planeKey[j] == plane.key) {
          g0 = ps.planeGain[j];
          d0 = std::fabs(dl - ps.planeDelay[j]) > 0.5 * count ? dl : ps.planeDelay[j];
          break;
        }
      }
      const double dStep = (dl - d0) * inverseCount;
      const double gStep = (g - g0) * inverseCount;
      for (int k = 0; k < count; ++k) {
        const double x = ringRead(h->ring, h->mask, h->written, (double)(n0 + k) - (d0 + dStep * (k + 1)));
        out[k] += (float)((g0 + gStep * (k + 1)) * x);
      }
      planeDelay[planeCount] = dl;
      planeGain[planeCount] = g;
      planeKey[planeCount] = plane.key;
      ++planeCount;
    }
    ps.planeCount = planeCount;
    for (int j = 0; j < planeCount; ++j) {
      ps.planeDelay[j] = planeDelay[j];
      ps.planeGain[j] = planeGain[j];
      ps.planeKey[j] = planeKey[j];
    }
  }

  if (reverb)
    r->mReverb.process(send, out, count);
  if (r->mNoiseRms > 0.0) {
    for (int k = 0; k < count; ++k)
      out[k] += (float)(r->mNoiseRms * r->nextGaussian());
  }

  r->mPending.insert(r->mPending.end(), r->mBlock.begin(), r->mBlock.end());
  const size_t maxPending = (size_t)(MAX_PENDING_SECONDS * rate);
  if (r->mPending.size() > maxPending)
    r->mPending.erase(r->mPending.begin(), r->mPending.begin() + (r->mPending.size() - maxPending));
  r->mNextIndex = n0 + count;
}

void WbAcousticEngine::exportLocal(double t0, double t1, const std::vector<int> &rates) {
  std::vector<WbAcousticBridge::Emission> emissions;
  std::vector<std::vector<float>> buffers;
  buffers.reserve(gEmitters.size() * rates.size());
  for (const WbAcousticEmitter *e : gEmitters) {
    if (e->mRemote)
      continue;
    for (const WbAcousticEmitter::History *h : e->mHistories) {
      if (std::find(rates.begin(), rates.end(), h->rate) == rates.end())
        continue;
      const int64_t n0 = sampleIndex(t0, h->rate);
      const int64_t n1 = sampleIndex(t1, h->rate);
      if (h->lastNonZero < n0)
        continue;
      buffers.push_back(std::vector<float>(n1 - n0));
      for (int64_t m = n0; m < n1; ++m)
        buffers.back()[m - n0] = h->ring[m & h->mask];
      WbAcousticBridge::Emission emission;
      emission.id = e->mId;
      emission.position = e->mPosition;
      emission.direction = e->mDirection;
      emission.pattern = e->mPattern;
      emission.rate = h->rate;
      emission.firstSample = n0;
      emission.samples = buffers.back().data();
      emission.count = (int)(n1 - n0);
      emissions.push_back(emission);
    }
  }
  gBridge->publish(t0, t1, emissions);
}

void WbAcousticEngine::importRemote(double t0, double t1) {
  std::vector<WbAcousticBridge::Emission> remote;
  gBridge->collect(t0, t1, remote);
  for (const WbAcousticBridge::Emission &emission : remote) {
    WbAcousticEmitter *e = NULL;
    std::unordered_map<uint64_t, WbAcousticEmitter *>::iterator it = gRemoteEmitters.find(emission.id);
    if (it == gRemoteEmitters.end()) {
      e = createEmitter();
      e->mRemote = true;
      gRemoteEmitters[emission.id] = e;
    } else
      e = it->second;
    gRemoteLastSeen[emission.id] = t1;
    e->mPosition = emission.position;
    e->setDirection(emission.direction);
    e->mPattern = emission.pattern;
    WbAcousticEmitter::History *h = e->history(emission.rate);
    const int64_t latency = (int64_t)std::llround(gParameters.bridgeLatency * emission.rate);
    for (int k = 0; k < emission.count; ++k) {
      const int64_t m = emission.firstSample + latency + k;
      if (m <= h->written - (h->mask + 1))
        continue;  // too late
      if (m > h->written) {
        for (int64_t g = h->written; g < m; ++g)
          h->ring[g & h->mask] = 0.0f;
      }
      h->ring[m & h->mask] = emission.samples[k];
      if (emission.samples[k] != 0.0f)
        h->lastNonZero = std::max(h->lastNonZero, m);
      if (m >= h->written)
        h->written = m + 1;
    }
  }
  // forget remote sources not heard for 1 s
  for (std::unordered_map<uint64_t, double>::iterator it = gRemoteLastSeen.begin(); it != gRemoteLastSeen.end();) {
    if (it->second < t1 - 1000.0) {
      std::unordered_map<uint64_t, WbAcousticEmitter *>::iterator e = gRemoteEmitters.find(it->first);
      if (e != gRemoteEmitters.end()) {
        e->second->mReleased = true;
        gRemoteEmitters.erase(e);
      }
      it = gRemoteLastSeen.erase(it);
    } else
      ++it;
  }
}

void WbAcousticEngine::purgeEmitters(double timeMs) {
  std::vector<WbAcousticEmitter *> kept;
  kept.reserve(gEmitters.size());
  for (WbAcousticEmitter *e : gEmitters) {
    if (!e->mReleased || e->mPlaying) {
      kept.push_back(e);
      continue;
    }
    bool drained = true;
    for (const WbAcousticEmitter::History *h : e->mHistories) {
      const int64_t now = sampleIndex(timeMs, h->rate);
      const double maxDelay = (gParameters.maxDistance / gParameters.speedOfSound + gParameters.bridgeLatency) * h->rate;
      if (h->lastNonZero >= now - maxDelay - 8) {
        drained = false;
        break;
      }
    }
    if (drained) {
      for (WbAcousticReceiver *r : gReceivers)
        r->mPairs.erase(e->mId);
      delete e;
    } else
      kept.push_back(e);
  }
  gEmitters.swap(kept);
}

void WbAcousticEngine::step(double timeMs, double timeStepMs) {
  const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  static bool profileChecked = false;
  if (!profileChecked) {
    profileChecked = true;
    gProfile = getenv("WEBOTS_ACOUSTICS_PROFILE") != NULL;
  }
  if (timeStepMs <= 0.0)
    return;
  if (timeStepMs > gLastTimeStep + 1e-9) {
    // longer blocks need longer histories
    gLastTimeStep = timeStepMs;
    for (WbAcousticEmitter *e : gEmitters) {
      for (WbAcousticEmitter::History *h : e->mHistories)
        delete h;
      e->mHistories.clear();
    }
  }
  const double t0 = timeMs;
  const double t1 = timeMs + timeStepMs;
  const bool active = isActive();
  if (active) {
    std::vector<int> rates;
    for (const WbAcousticReceiver *r : gReceivers) {
      if (r->mEnabled && std::find(rates.begin(), rates.end(), r->mSampleRate) == rates.end())
        rates.push_back(r->mSampleRate);
    }
    std::sort(rates.begin(), rates.end());
    for (int rate : rates) {
      const int64_t n0 = sampleIndex(t0, rate);
      const int count = (int)(sampleIndex(t1, rate) - n0);
      for (WbAcousticEmitter *e : gEmitters) {
        if (!e->mRemote)
          renderEmitter(e, rate, n0, count, t0);
      }
    }
    if (gBridge) {
      exportLocal(t0, t1, rates);
      importRemote(t0, t1);
    }
  }

  const double dt = 0.001 * timeStepMs;
  for (WbAcousticEmitter *e : gEmitters) {
    if (!e->mRemote)
      e->advance(dt);
  }

  int receivers = 0;
  if (active) {
    for (WbAcousticReceiver *r : gReceivers) {
      if (!r->mEnabled)
        continue;
      ++receivers;
      updatePlanes(r);
      const int64_t n0 = sampleIndex(t0, r->mSampleRate);
      renderReceiver(r, n0, (int)(sampleIndex(t1, r->mSampleRate) - n0));
    }
  }
  purgeEmitters(t1);

  const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
  gStatistics.emitters = (int)gEmitters.size();
  gStatistics.receivers = receivers;
  gStatistics.lastStepMicroseconds = us;
  if (active) {
    gStatistics.totalMicroseconds += us;
    ++gStatistics.steps;
  }
  if (gProfile && active && t1 >= gNextProfileReport) {
    gNextProfileReport = t1 + 10000.0;
    fprintf(
      stderr,
      "acoustics t=%.1fs: %d emitters, %d receivers, %lld steps, %lld pair-steps, %lld rays, %.1f us/step, %.2f us/pair-step\n",
      t1 * 0.001, gStatistics.emitters, receivers, (long long)gStatistics.steps, (long long)gStatistics.pairSteps,
      (long long)gStatistics.rayCasts, gStatistics.totalMicroseconds / std::max<int64_t>(1, gStatistics.steps),
      gStatistics.pairSteps > 0 ? gStatistics.totalMicroseconds / gStatistics.pairSteps : 0.0);
  }
}
