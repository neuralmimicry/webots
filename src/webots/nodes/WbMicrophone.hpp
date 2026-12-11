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

#ifndef WB_MICROPHONE_HPP
#define WB_MICROPHONE_HPP

#include "WbSFDouble.hpp"
#include "WbSFInt.hpp"
#include "WbSFString.hpp"
#include "WbSolidDevice.hpp"

class WbAcousticReceiver;
class WbSensor;

// A mono microphone. While enabled, the acoustic simulation (WbAcousticEngine) renders its signal block by block at
// every basic time step; each refresh sends every sample rendered since the previous one (contiguous stream).
class WbMicrophone : public WbSolidDevice {
  Q_OBJECT

public:
  // constructors and destructor
  explicit WbMicrophone(WbTokenizer *tokenizer = NULL);
  WbMicrophone(const WbMicrophone &other);
  explicit WbMicrophone(const WbNode &other);
  virtual ~WbMicrophone() override;

  // reimplemented public functions
  int nodeType() const override { return WB_NODE_MICROPHONE; }
  void preFinalize() override;
  void postFinalize() override;
  void handleMessage(QDataStream &stream) override;
  void writeAnswer(WbDataStream &stream) override;
  void writeConfigure(WbDataStream &stream) override;
  void postPhysicsStep() override;
  void reset(const QString &id) override;

  // field accessors
  double aperture() const { return mAperture->value(); }
  double sensitivity() const { return mSensitivity->value(); }
  int sampleRate() const { return mSampleRate->value(); }

  WbAcousticReceiver *receiver() const { return mReceiver; }

private:
  // user accessible fields
  WbSFDouble *mAperture;
  WbSFDouble *mSensitivity;
  WbSFInt *mSampleRate;
  WbSFString *mSampleFormat;
  WbSFString *mPolarPattern;
  WbSFDouble *mSelfNoise;

  WbSensor *mSensor;
  WbAcousticReceiver *mReceiver;
  double mLastAnswerTime;  // simulation time of the last answer, to leave immediate answers untouched
  double mLastDelivery;    // simulation time covered by the last delivered sample block
  bool mWarnedDisabled;

  WbMicrophone &operator=(const WbMicrophone &);  // non copyable
  WbNode *clone() const override { return new WbMicrophone(*this); }
  void init();
  void updateReceiverEnabled();
  QByteArray takeSamples();

private slots:
  void updateAperture();
  void updateSensitivity();
  void updateSampleRate();
  void updateSampleFormat();
  void updatePolarPattern();
  void updateSelfNoise();
};

#endif
