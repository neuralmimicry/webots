// Copyright 2026 neuralmimicry.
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

#ifndef WB_ACOUSTICS_HPP
#define WB_ACOUSTICS_HPP

//
// Description: world-level parameters of the acoustic simulation (WorldInfo.acoustics)
//

#include "WbAcousticEngine.hpp"
#include "WbBaseNode.hpp"
#include "WbSFBool.hpp"
#include "WbSFDouble.hpp"

class WbAcoustics : public WbBaseNode {
  Q_OBJECT

public:
  explicit WbAcoustics(WbTokenizer *tokenizer = NULL);
  WbAcoustics(const WbAcoustics &other);
  explicit WbAcoustics(const WbNode &other);
  virtual ~WbAcoustics() override;

  int nodeType() const override { return WB_NODE_ACOUSTICS; }
  void preFinalize() override;
  void postFinalize() override;

  WbAcousticEngine::Parameters parameters() const;

  // apply the parameters of this node, or the defaults if node is NULL, to the acoustic engine
  static void apply(const WbAcoustics *node);

signals:
  void changed();

private:
  WbSFBool *mEnabled;
  WbSFDouble *mSpeedOfSound;
  WbSFDouble *mMaxDistance;
  WbSFDouble *mMinDistance;
  WbSFDouble *mAirAbsorption;
  WbSFBool *mOcclusion;
  WbSFDouble *mOcclusionAttenuation;
  WbSFDouble *mOcclusionCutoff;
  WbSFBool *mReflections;
  WbSFDouble *mReflectionCoefficient;
  WbSFDouble *mReflectionRange;
  WbSFDouble *mReverberationTime;
  WbSFDouble *mReverberationLevel;
  WbSFDouble *mContactSoundLevel;
  WbSFDouble *mMotorSoundLevel;
  WbSFDouble *mBridgeLatency;

  WbAcoustics &operator=(const WbAcoustics &);  // non copyable
  WbNode *clone() const override { return new WbAcoustics(*this); }
  void init();
  void checkPositive(WbSFDouble *field, double minimum, const QString &name);

private slots:
  void updateParameters();
};

#endif
