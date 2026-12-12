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

#include "WbMicrophone.hpp"

#include "WbAcousticEngine.hpp"
#include "WbDataStream.hpp"
#include "WbSensor.hpp"
#include "WbSimulationState.hpp"
#include "WbWorld.hpp"
#include "WbWorldInfo.hpp"

#include "../../controller/c/messages.h"

#include <QtCore/QDataStream>
#include <QtCore/QtEndian>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>

void WbMicrophone::init() {
  mSensor = NULL;
  mReceiver = NULL;
  mLastAnswerTime = -1.0;
  mLastDelivery = 0.0;
  mWarnedDisabled = false;

  mAperture = findSFDouble("aperture");
  mSensitivity = findSFDouble("sensitivity");
  mSampleRate = findSFInt("sampleRate");
  mSampleFormat = findSFString("sampleFormat");
  mPolarPattern = findSFString("polarPattern");
  mSelfNoise = findSFDouble("selfNoise");
}

WbMicrophone::WbMicrophone(WbTokenizer *tokenizer) : WbSolidDevice("Microphone", tokenizer) {
  init();
}

WbMicrophone::WbMicrophone(const WbMicrophone &other) : WbSolidDevice(other) {
  init();
}

WbMicrophone::WbMicrophone(const WbNode &other) : WbSolidDevice(other) {
  init();
}

WbMicrophone::~WbMicrophone() {
  WbAcousticEngine::destroyReceiver(mReceiver);
  delete mSensor;
}

void WbMicrophone::preFinalize() {
  WbSolidDevice::preFinalize();
  mSensor = new WbSensor();
  mReceiver = WbAcousticEngine::createReceiver();
  mReceiver->setOwner(this);
  updateAperture();
  updateSensitivity();
  updateSampleRate();
  updateSampleFormat();
  updatePolarPattern();
  updateSelfNoise();
}

void WbMicrophone::postFinalize() {
  WbSolidDevice::postFinalize();
  connect(mAperture, &WbSFDouble::changed, this, &WbMicrophone::updateAperture);
  connect(mSensitivity, &WbSFDouble::changed, this, &WbMicrophone::updateSensitivity);
  connect(mSampleRate, &WbSFInt::changed, this, &WbMicrophone::updateSampleRate);
  connect(mSampleFormat, &WbSFString::changed, this, &WbMicrophone::updateSampleFormat);
  connect(mPolarPattern, &WbSFString::changed, this, &WbMicrophone::updatePolarPattern);
  connect(mSelfNoise, &WbSFDouble::changed, this, &WbMicrophone::updateSelfNoise);
}

void WbMicrophone::reset(const QString &id) {
  WbSolidDevice::reset(id);
  mLastAnswerTime = -1.0;
  mLastDelivery = 0.0;
  if (mReceiver) {
    mReceiver->setEnabled(false);
    mReceiver->clearPending();
  }
}

void WbMicrophone::updateAperture() {
  if (mAperture->value() < 0.0 && mAperture->value() != -1.0)
    parsingWarn(tr("'aperture' must be either -1 (infinity) or between 0 and 2*pi."));
  mReceiver->setAperture(mAperture->value() < 0.0 ? -1.0 : mAperture->value());
}

void WbMicrophone::updateSensitivity() {
  mReceiver->setSensitivity(mSensitivity->value());
  updateSelfNoise();
}

void WbMicrophone::updateSampleRate() {
  if (mSampleRate->value() < 8000 || mSampleRate->value() > 96000) {
    parsingWarn(tr("'sampleRate' must be between 8000 and 96000 Hz."));
    mSampleRate->setValue(qBound(8000, mSampleRate->value(), 96000));  // calls this slot again once connected
  }
  mReceiver->setSampleRate(qBound(8000, mSampleRate->value(), 96000));
}

void WbMicrophone::updateSampleFormat() {
  if (mSampleFormat->value() != "int16" && mSampleFormat->value() != "float32") {
    parsingWarn(tr("'sampleFormat' must be either \"int16\" or \"float32\"."));
    mSampleFormat->setValue("int16");
  }
}

void WbMicrophone::updatePolarPattern() {
  bool ok = false;
  const double a = WbAcousticPattern::fromName(mPolarPattern->value(), &ok);
  if (!ok) {
    parsingWarn(tr("Unknown 'polarPattern': '%1', use one of: %2.")
                  .arg(mPolarPattern->value())
                  .arg(WbAcousticPattern::names().join(", ")));
    mPolarPattern->setValue("omnidirectional");
    mReceiver->setPattern(1.0);
    return;
  }
  mReceiver->setPattern(a);
}

void WbMicrophone::updateSelfNoise() {
  mReceiver->setSelfNoise(mSelfNoise->value());
}

void WbMicrophone::updateReceiverEnabled() {
  const bool enabled = mSensor && mSensor->isEnabled() && isPowerOn();
  if (enabled && !mReceiver->isEnabled()) {
    // deterministic self noise: seeded by the world seed and the node id
    const WbWorld *world = WbWorld::instance();
    const int worldSeed = world && world->worldInfo() ? world->worldInfo()->randomSeed() : 0;
    mReceiver->setSeed(((uint64_t)(uint32_t)worldSeed << 32) ^ (uint64_t)(uint32_t)uniqueId() ^ 0x6D6963ULL);
  }
  mReceiver->setEnabled(enabled);
}

void WbMicrophone::postPhysicsStep() {
  WbSolidDevice::postPhysicsStep();
  updateReceiverEnabled();
  if (mReceiver->isEnabled())
    mReceiver->setPose(position(), rotationMatrix() * WbVector3(1.0, 0.0, 0.0));
}

void WbMicrophone::writeConfigure(WbDataStream &stream) {
  mSensor->connectToRobotSignal(robot());

  stream << tag();
  stream << (unsigned char)C_CONFIGURE;
  stream << (double)mAperture->value();
  stream << (double)mSensitivity->value();
}

QByteArray WbMicrophone::takeSamples() {
  const double now = WbSimulationState::instance()->time();
  const int rate = mReceiver->sampleRate();
  std::vector<float> samples;
  if (WbAcousticEngine::parameters().enabled)
    mReceiver->takePending(samples);
  else {
    // acoustic simulation switched off in WorldInfo.acoustics: the microphone is deaf but keeps its timing
    if (!mWarnedDisabled) {
      warn(tr("The acoustic simulation is disabled (WorldInfo.acoustics.enabled is FALSE): the microphone returns silence."));
      mWarnedDisabled = true;
    }
    const int64_t count = WbAcousticEngine::sampleIndex(now, rate) - WbAcousticEngine::sampleIndex(mLastDelivery, rate);
    samples.assign(count > 0 ? count : 0, 0.0f);
    mReceiver->clearPending();
  }
  mLastDelivery = now;

  QByteArray data;
  if (mSampleFormat->value() == "float32") {
    data.resize((int)(samples.size() * sizeof(float)));
    char *out = data.data();
    for (size_t i = 0; i < samples.size(); ++i)
      memcpy(out + 4 * i, &samples[i], 4);  // little-endian hosts (x86_64, aarch64)
  } else {
    data.resize((int)(samples.size() * sizeof(qint16)));
    char *out = data.data();
    for (size_t i = 0; i < samples.size(); ++i) {
      double v = samples[i];
      v = v > 1.0 ? 1.0 : (v < -1.0 ? -1.0 : v);
      qToLittleEndian<qint16>((qint16)std::lround(v * 32767.0), out + 2 * i);
    }
  }
  return data;
}

void WbMicrophone::writeAnswer(WbDataStream &stream) {
  if (!isPowerOn() || !mSensor->isEnabled())
    return;
  const double now = WbSimulationState::instance()->time();
  if (now == mLastAnswerTime)
    return;  // immediate answer during the same step: keep the block already delivered
  mLastAnswerTime = now;
  QByteArray data;
  if (mSensor->needToRefresh()) {
    data = takeSamples();
    mSensor->updateTimer();
  }
  // a block (possibly empty) at every step: the controller never sees the same samples twice
  stream << tag();
  stream << (unsigned char)C_MICROPHONE_RECEIVE;
  stream << (int)data.size();
  if (!data.isEmpty())
    stream.writeRawData(data.constData(), data.size());
}

void WbMicrophone::handleMessage(QDataStream &stream) {
  unsigned char command;
  stream >> command;

  switch (command) {
    case C_SET_SAMPLING_PERIOD: {
      short rate;
      stream >> rate;
      mSensor->setRefreshRate(rate);
      mLastDelivery = WbSimulationState::instance()->time();
      mLastAnswerTime = -1.0;
      mReceiver->clearPending();
      return;
    }
    default:
      assert(0);
  }
}
