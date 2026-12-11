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

#include "WbAcoustics.hpp"

#include "WbField.hpp"
#include "WbWorld.hpp"
#include "WbWorldInfo.hpp"

void WbAcoustics::init() {
  mEnabled = findSFBool("enabled");
  mSpeedOfSound = findSFDouble("speedOfSound");
  mMaxDistance = findSFDouble("maxDistance");
  mMinDistance = findSFDouble("minDistance");
  mAirAbsorption = findSFDouble("airAbsorption");
  mOcclusion = findSFBool("occlusion");
  mOcclusionAttenuation = findSFDouble("occlusionAttenuation");
  mOcclusionCutoff = findSFDouble("occlusionCutoff");
  mReflections = findSFBool("reflections");
  mReflectionCoefficient = findSFDouble("reflectionCoefficient");
  mReflectionRange = findSFDouble("reflectionRange");
  mReverberationTime = findSFDouble("reverberationTime");
  mReverberationLevel = findSFDouble("reverberationLevel");
  mContactSoundLevel = findSFDouble("contactSoundLevel");
  mMotorSoundLevel = findSFDouble("motorSoundLevel");
  mBridgeLatency = findSFDouble("bridgeLatency");
}

WbAcoustics::WbAcoustics(WbTokenizer *tokenizer) : WbBaseNode("Acoustics", tokenizer) {
  init();
}

WbAcoustics::WbAcoustics(const WbAcoustics &other) : WbBaseNode(other) {
  init();
}

WbAcoustics::WbAcoustics(const WbNode &other) : WbBaseNode(other) {
  init();
}

WbAcoustics::~WbAcoustics() {
}

void WbAcoustics::checkPositive(WbSFDouble *field, double minimum, const QString &name) {
  if (field->value() < minimum) {
    parsingWarn(tr("'%1' must be greater than or equal to %2.").arg(name).arg(minimum));
    field->setValue(minimum);
  }
}

void WbAcoustics::preFinalize() {
  WbBaseNode::preFinalize();
  checkPositive(mSpeedOfSound, 1.0, "speedOfSound");
  checkPositive(mMaxDistance, 0.1, "maxDistance");
  checkPositive(mMinDistance, 0.0001, "minDistance");
  checkPositive(mAirAbsorption, 0.0, "airAbsorption");
  checkPositive(mOcclusionAttenuation, 0.0, "occlusionAttenuation");
  checkPositive(mOcclusionCutoff, 20.0, "occlusionCutoff");
  checkPositive(mReflectionCoefficient, 0.0, "reflectionCoefficient");
  if (mReflectionCoefficient->value() > 1.0) {
    parsingWarn(tr("'reflectionCoefficient' must be less than or equal to 1."));
    mReflectionCoefficient->setValue(1.0);
  }
  checkPositive(mReflectionRange, 0.0, "reflectionRange");
  checkPositive(mReverberationTime, 0.0, "reverberationTime");
  checkPositive(mBridgeLatency, 0.0, "bridgeLatency");
}

void WbAcoustics::postFinalize() {
  WbBaseNode::postFinalize();
  const QList<WbField *> &fieldList = fields();
  foreach (const WbField *field, fieldList)
    connect(field, &WbField::valueChanged, this, &WbAcoustics::updateParameters);
}

void WbAcoustics::updateParameters() {
  const WbWorld *world = WbWorld::instance();
  if (world && world->worldInfo() && world->worldInfo()->acoustics() == this)
    apply(this);
  emit changed();
}

WbAcousticEngine::Parameters WbAcoustics::parameters() const {
  WbAcousticEngine::Parameters p;
  p.enabled = mEnabled->value();
  p.speedOfSound = mSpeedOfSound->value();
  p.maxDistance = mMaxDistance->value();
  p.minDistance = mMinDistance->value();
  p.airAbsorption = mAirAbsorption->value();
  p.occlusion = mOcclusion->value();
  p.occlusionAttenuation = mOcclusionAttenuation->value();
  p.occlusionCutoff = mOcclusionCutoff->value();
  p.reflections = mReflections->value();
  p.reflectionCoefficient = mReflectionCoefficient->value();
  p.reflectionRange = mReflectionRange->value();
  p.reverberationTime = mReverberationTime->value();
  p.reverberationLevel = mReverberationLevel->value();
  p.contactSoundLevel = mContactSoundLevel->value();
  p.motorSoundLevel = mMotorSoundLevel->value();
  p.bridgeLatency = mBridgeLatency->value();
  return p;
}

void WbAcoustics::apply(const WbAcoustics *node) {
  WbAcousticEngine::setParameters(node ? node->parameters() : WbAcousticEngine::Parameters());
}
