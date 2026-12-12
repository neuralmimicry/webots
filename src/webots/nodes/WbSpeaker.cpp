// Copyright 1996-2026 Cyberbotics Ltd.
// Copyright 2026 neuralmimicry (simulated acoustics, PCM streaming, ambient sources).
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

#include "WbSpeaker.hpp"

#include "WbAcousticEngine.hpp"
#include "WbDataStream.hpp"
#include "WbDownloadManager.hpp"
#include "WbDownloader.hpp"
#include "WbNetwork.hpp"
#include "WbNodeUtilities.hpp"
#include "WbOdeContact.hpp"
#include "WbOdeGeomData.hpp"
#include "WbProtoManager.hpp"
#include "WbProtoModel.hpp"
#include "WbRobot.hpp"
#include "WbSimulationState.hpp"
#include "WbSoundClip.hpp"
#include "WbSoundEngine.hpp"
#include "WbSoundSource.hpp"
#include "WbStandardPaths.hpp"
#include "WbUrl.hpp"
#include "WbWorld.hpp"

#include "../../controller/c/messages.h"

#include <QtCore/QBuffer>
#include <QtCore/QByteArray>
#include <QtCore/QDataStream>
#include <QtCore/QDir>

#include <ode/ode.h>

#include <cassert>
#include <cmath>
#include <vector>

#define TEXT_TO_SPEECH_KEY "WB_TEXT_TO_SPEECH"

void WbSpeaker::init() {
  mControllerDir = "";
  mSoundSourcesMap.clear();
  mPlayingSoundSourcesMap.clear();
  mEngine = QString("pico");
  mLanguage = QString("en-US");

  mSoundLevel = findSFDouble("soundLevel");
  mPolarPattern = findSFString("polarPattern");
  mSound = findSFString("sound");
  mTrigger = findSFString("trigger");
  mTriggerPeriod = findSFDouble("triggerPeriod");
  mTriggerThreshold = findSFDouble("triggerThreshold");
  mPattern = 1.0;
  mStreamEmitter = NULL;
  mLastReportedQueue = 0;
  mAmbientSource = NULL;
  mAmbientClip = NULL;
  mDownloader = NULL;
  mAmbientStarted = false;
  mNextPeriodicTrigger = 0.0;
  mLastContactTrigger = -1e9;
}

WbSpeaker::WbSpeaker(WbTokenizer *tokenizer) : WbSolidDevice("Speaker", tokenizer) {
  init();
}

WbSpeaker::WbSpeaker(const WbSpeaker &other) : WbSolidDevice(other) {
  init();
}

WbSpeaker::WbSpeaker(const WbNode &other) : WbSolidDevice(other) {
  init();
}

WbSpeaker::~WbSpeaker() {
  foreach (WbSoundSource *source, mSoundSourcesMap) {
    if (source)
      WbSoundEngine::deleteSource(source);
  }
  mSoundSourcesMap.clear();
  mPlayingSoundSourcesMap.clear();

  foreach (QByteArray *buffer, mStreamedSoundDataMap)
    delete buffer;
  mStreamedSoundDataMap.clear();

  if (mAmbientSource)
    WbSoundEngine::deleteSource(mAmbientSource);
  WbAcousticEngine::releaseEmitter(mStreamEmitter);
  delete mDownloader;
}

void WbSpeaker::preFinalize() {
  WbSolidDevice::preFinalize();
  mStreamEmitter = WbAcousticEngine::createEmitter();
  updatePolarPattern();
  updateTrigger();
  updateAmbient();
}

void WbSpeaker::postFinalize() {
  WbSolidDevice::postFinalize();
  WbRobot *robot = WbNodeUtilities::findRobotAncestor(this);
  if (robot)
    mControllerDir = robot->controllerDir();
  connect(mSoundLevel, &WbSFDouble::changed, this, &WbSpeaker::updateSoundLevel);
  connect(mPolarPattern, &WbSFString::changed, this, &WbSpeaker::updatePolarPattern);
  connect(mSound, &WbSFString::changed, this, &WbSpeaker::updateAmbient);
  connect(mTrigger, &WbSFString::changed, this, &WbSpeaker::updateTrigger);
}

void WbSpeaker::reset(const QString &id) {
  WbSolidDevice::reset(id);
  mAmbientStarted = false;
  mNextPeriodicTrigger = 0.0;
  mLastContactTrigger = -1e9;
  mTouching.clear();
  mLastReportedQueue = 0;
  if (mStreamEmitter)
    mStreamEmitter->clearStream();
}

void WbSpeaker::downloadAssets() {
  WbSolidDevice::downloadAssets();
  const QString &soundString = mSound->value();
  if (soundString.isEmpty())
    return;
  const QString &completeUrl = WbUrl::computePath(this, "sound", soundString);
  if (!WbUrl::isWeb(completeUrl) || WbNetwork::instance()->isCachedWithMapUpdate(completeUrl))
    return;
  delete mDownloader;
  mDownloader = WbDownloadManager::instance()->createDownloader(QUrl(completeUrl), this);
  if (isPostFinalizedCalled())
    connect(mDownloader, &WbDownloader::complete, this, &WbSpeaker::updateAmbient);
  mDownloader->download();
}

void WbSpeaker::updateSoundLevel() {
  foreach (WbSoundSource *source, mSoundSourcesMap) {
    if (source)
      updateSoundSource(source);
  }
  if (mAmbientSource)
    updateSoundSource(mAmbientSource);
  updateStreamEmitter();
}

void WbSpeaker::updatePolarPattern() {
  bool ok = false;
  mPattern = WbAcousticPattern::fromName(mPolarPattern->value(), &ok);
  if (!ok) {
    parsingWarn(tr("Unknown 'polarPattern': '%1', use one of: %2.")
                  .arg(mPolarPattern->value())
                  .arg(WbAcousticPattern::names().join(", ")));
    mPolarPattern->setValue("omnidirectional");
    return;
  }
  updateSoundLevel();
}

void WbSpeaker::updateTrigger() {
  static const QStringList triggers = QStringList() << "none"
                                                    << "start"
                                                    << "loop"
                                                    << "periodic"
                                                    << "contact";
  if (!triggers.contains(mTrigger->value())) {
    parsingWarn(tr("'trigger' must be one of: %1.").arg(triggers.join(", ")));
    mTrigger->setValue("none");
    return;
  }
  mAmbientStarted = false;
  mNextPeriodicTrigger = WbSimulationState::instance()->time();
  if (mAmbientSource && (mTrigger->value() == "none" || mTrigger->value() != "loop"))
    mAmbientSource->setLooping(false);
  if (mAmbientSource && mTrigger->value() == "none")
    mAmbientSource->stop();
}

void WbSpeaker::updateAmbient() {
  mAmbientClip = NULL;
  const QString &soundString = mSound->value();
  if (!soundString.isEmpty()) {
    const QString &completeUrl = WbUrl::computePath(this, "sound", soundString, true);
    if (WbUrl::isWeb(completeUrl)) {
      if (mDownloader && !mDownloader->error().isEmpty()) {
        warn(mDownloader->error());
        delete mDownloader;
        mDownloader = NULL;
        return;
      }
      if (!WbNetwork::instance()->isCachedWithMapUpdate(completeUrl)) {
        downloadAssets();
        return;
      }
    }
    const QString extension = completeUrl.mid(completeUrl.lastIndexOf('.') + 1).toLower();
    if (WbUrl::isWeb(completeUrl))
      mAmbientClip = WbSoundEngine::sound(WbNetwork::instance()->get(completeUrl), extension);
    else if (!(completeUrl.isEmpty() || completeUrl == WbUrl::missingTexture()))
      mAmbientClip = WbSoundEngine::sound(completeUrl, extension);
  }
  if (mAmbientSource) {
    mAmbientSource->stop();
    mAmbientSource->setSoundClip(mAmbientClip);
  }
  mAmbientStarted = false;
}

void WbSpeaker::updateStreamEmitter() {
  if (!mStreamEmitter)
    return;
  mStreamEmitter->setPosition(position());
  mStreamEmitter->setDirection(rotationMatrix() * WbVector3(1, 0, 0));
  mStreamEmitter->setVelocity(linearVelocity());
  mStreamEmitter->setSoundLevel(mSoundLevel->value());
  mStreamEmitter->setPattern(mPattern);
  mStreamEmitter->setOwner(this);
}

double WbSpeaker::contactImpactSpeed() {
  // new contacts between the bounding objects of this Speaker (or of the Solid it belongs to) and anything else
  const WbWorld *world = WbWorld::instance();
  if (!world)
    return 0.0;
  const WbSolid *ownSolids[2] = {this, upperSolid()};
  static const long long int magic = 0x7765626F7473LL;
  QSet<const void *> touching;
  double speed = 0.0;
  foreach (const WbOdeContact &contact, world->odeContacts()) {
    const dContactGeom &c = contact.contactGeom();
    const WbOdeGeomData *d1 = static_cast<const WbOdeGeomData *>(dGeomGetData(c.g1));
    const WbOdeGeomData *d2 = static_cast<const WbOdeGeomData *>(dGeomGetData(c.g2));
    const WbSolid *s1 = d1 && d1->magicNumber() == magic ? d1->solid() : NULL;
    const WbSolid *s2 = d2 && d2->magicNumber() == magic ? d2->solid() : NULL;
    const bool own1 = s1 && (s1 == ownSolids[0] || s1 == ownSolids[1]);
    const bool own2 = s2 && (s2 == ownSolids[0] || s2 == ownSolids[1]);
    if (own1 == own2)
      continue;
    const void *other = own1 ? (s2 ? static_cast<const void *>(s2) : static_cast<const void *>(c.g2)) :
                               (s1 ? static_cast<const void *>(s1) : static_cast<const void *>(c.g1));
    touching.insert(other);
    if (mTouching.contains(other))
      continue;  // not a new contact
    dVector3 v1 = {0, 0, 0}, v2 = {0, 0, 0};
    const dBodyID b1 = dGeomGetBody(c.g1), b2 = dGeomGetBody(c.g2);
    if (b1)
      dBodyGetPointVel(b1, c.pos[0], c.pos[1], c.pos[2], v1);
    if (b2)
      dBodyGetPointVel(b2, c.pos[0], c.pos[1], c.pos[2], v2);
    const double dv =
      std::sqrt((v1[0] - v2[0]) * (v1[0] - v2[0]) + (v1[1] - v2[1]) * (v1[1] - v2[1]) + (v1[2] - v2[2]) * (v1[2] - v2[2]));
    // soft contacts: right after the first contact step the bodies still approach or rebound
    const double depthSpeed = c.depth / (0.001 * WbWorld::instance()->basicTimeStep());
    speed = std::max(speed, std::max(dv, depthSpeed));
  }
  mTouching = touching;
  return speed;
}

void WbSpeaker::processAmbient() {
  const QString &trigger = mTrigger->value();
  if (trigger == "none" || !mAmbientClip)
    return;
  if (!mAmbientSource) {
    mAmbientSource = WbSoundEngine::createSource();
    mAmbientSource->setSoundClip(mAmbientClip);
  }
  updateSoundSource(mAmbientSource);
  const double now = WbSimulationState::instance()->time();
  if (trigger == "start") {
    if (!mAmbientStarted) {
      mAmbientSource->setLooping(false);
      mAmbientSource->setGain(1.0);
      mAmbientSource->play();
      mAmbientStarted = true;
    }
  } else if (trigger == "loop") {
    if (!mAmbientSource->isPlaying()) {
      mAmbientSource->setLooping(true);
      mAmbientSource->setGain(1.0);
      mAmbientSource->play();
    }
  } else if (trigger == "periodic") {
    if (now >= mNextPeriodicTrigger) {
      mAmbientSource->setLooping(false);
      mAmbientSource->setGain(1.0);
      mAmbientSource->stop();
      mAmbientSource->play();
      mNextPeriodicTrigger = now + 1000.0 * qMax(mTriggerPeriod->value(), 0.001);
    }
  } else if (trigger == "contact") {
    const double speed = contactImpactSpeed();
    if (speed >= mTriggerThreshold->value() && speed > 0.0 && now - mLastContactTrigger >= 50.0) {
      mAmbientSource->setLooping(false);
      // gain grows with the square root of the impact speed, full scale at 2 m/s
      mAmbientSource->setGain(qMin(1.0, std::sqrt(speed / 2.0)));
      mAmbientSource->stop();
      mAmbientSource->play();
      mLastContactTrigger = now;
    }
  }
}

void WbSpeaker::handleMessage(QDataStream &stream) {
  unsigned char command;

  stream >> command;
  switch (command) {
    case C_SPEAKER_PLAY_SOUND: {
      int numberOfSound = 0;
      stream >> numberOfSound;
      for (int i = 0; i < numberOfSound; ++i) {
        SoundPlayData playData(stream);
        playSound(playData);
      }
      return;
    }
    case C_SPEAKER_STOP: {
      short numberOfSound = 0;
      stream >> numberOfSound;
      // cppcheck-suppress knownConditionTrueFalse
      if (numberOfSound == 0)
        stopAll();
      else {
        for (int i = 0; i < numberOfSound; ++i) {
          short size;
          stream >> size;
          QByteArray sound(size, Qt::Uninitialized);
          stream.readRawData(sound.data(), size);
          stop(sound.constData());
        }
      }
      return;
    }
    case C_SPEAKER_SET_ENGINE: {
      short size;
      stream >> size;
      QByteArray engine(size, Qt::Uninitialized);
      stream.readRawData(engine.data(), size);
      mEngine = QString(engine.constData());
      return;
    }
    case C_SPEAKER_SET_LANGUAGE: {
      short size;
      stream >> size;
      QByteArray language(size, Qt::Uninitialized);
      stream.readRawData(language.data(), size);
      mLanguage = QString(language.constData());
      return;
    }
    case C_SPEAKER_STREAM: {
      int rate = 0, count = 0;
      stream >> rate;
      stream >> count;
      if (count > 0) {
        std::vector<float> samples(count);
        stream.readRawData(reinterpret_cast<char *>(samples.data()), count * (int)sizeof(float));  // little endian
        if (mStreamEmitter) {
          updateStreamEmitter();
          mStreamEmitter->streamSamples(samples.data(), count, rate);
        }
      }
      return;
    }
    case C_SPEAKER_SPEAK: {
      short size;
      double volume;
      stream >> size;
      QByteArray text(size, Qt::Uninitialized);
      stream.readRawData(text.data(), size);
      stream >> volume;
      playText(text.constData(), volume);
      return;
    }
    default:
      assert(0);
  }
}

void WbSpeaker::writeAnswer(WbDataStream &stream) {
  if (mStreamEmitter) {
    const int queue = mStreamEmitter->streamQueue();
    if (queue != mLastReportedQueue) {
      stream << (short unsigned int)tag();
      stream << (unsigned char)C_SPEAKER_STREAM_QUEUE;
      stream << (int)queue;
      mLastReportedQueue = queue;
    }
  }
  foreach (const WbSoundSource *source, mPlayingSoundSourcesMap) {
    if (!source->isPlaying()) {
      if (mPlayingSoundSourcesMap.key(source) == TEXT_TO_SPEECH_KEY) {
        stream << (short unsigned int)tag();
        stream << (unsigned char)C_SPEAKER_SPEAK_OVER;
      } else {
        stream << (short unsigned int)tag();
        stream << (unsigned char)C_SPEAKER_SOUND_OVER;
        const QByteArray name = mPlayingSoundSourcesMap.key(source).toUtf8();
        stream.writeRawData(name.constData(), name.size() + 1);
      }
      mPlayingSoundSourcesMap.remove(mPlayingSoundSourcesMap.key(source));
    }
  }
}

void WbSpeaker::postPhysicsStep() {
  WbSolidDevice::postPhysicsStep();
  foreach (WbSoundSource *source, mSoundSourcesMap) {
    if (source)
      updateSoundSource(source);
  }
  updateStreamEmitter();
  processAmbient();
}

void WbSpeaker::playText(const char *text, double volume) {
  if (!mSoundSourcesMap.contains(TEXT_TO_SPEECH_KEY)) {  // text-to-speech was never used
    WbSoundSource *source = WbSoundEngine::createSource();
    updateSoundSource(source);
    mSoundSourcesMap[TEXT_TO_SPEECH_KEY] = source;
  }
  WbSoundSource *source = mSoundSourcesMap.value(TEXT_TO_SPEECH_KEY, NULL);
  if (source) {
    source->stop();
    // cd to the controller directory (because some tags in the text may refeer to file relatively to the controller)
    QDir initialDir = QDir::current();
    if (!QDir::setCurrent(mControllerDir))
      this->warn(tr("Cannot change directory to: '%1'").arg(mControllerDir));
    const WbSoundClip *soundClip = WbSoundEngine::soundFromText(text, mEngine, mLanguage);
    QDir::setCurrent(initialDir.path());
    if (soundClip) {
      source->setSoundClip(soundClip);
      source->play();
      source->setGain(volume);
      mPlayingSoundSourcesMap[TEXT_TO_SPEECH_KEY] = source;
    }
  }
}

void WbSpeaker::playSound(SoundPlayData &playData) {
  const QString filename(playData.file());
  QString key(filename);
  if (playData.side() == -1)
    key += "_left";
  else if (playData.side() == 1)
    key += "_right";

  // Controller streamed sound data available ? New content for a known file replaces it (controller-generated sound)
  bool reload = false;
  if (playData.rawLength()) {
    if (!mStreamedSoundDataMap.contains(filename))
      mStreamedSoundDataMap[filename] = new QByteArray(playData.rawData());
    else if (*mStreamedSoundDataMap[filename] != playData.rawData()) {
      *mStreamedSoundDataMap[filename] = playData.rawData();
      reload = true;
    }
  }
  QByteArray *cachedSoundData = NULL;
  if (mStreamedSoundDataMap.contains(filename))
    cachedSoundData = mStreamedSoundDataMap[filename];

  if (reload && mSoundSourcesMap.contains(key)) {
    WbSoundSource *source = mSoundSourcesMap.value(key, NULL);
    const QString extension = filename.mid(filename.lastIndexOf('.') + 1).toLower();
    QBuffer device(cachedSoundData);
    device.open(QBuffer::ReadOnly);
    WbSoundClip *soundClip = WbSoundEngine::sound(filename, extension, &device, playData.balance(), playData.side());
    if (soundClip && source) {
      source->stop();
      device.seek(0);
      try {
        soundClip->load(filename, extension, &device, playData.balance(), playData.side());
      } catch (const QString &e) {
        this->warn(tr("Impossible to reload '%1': %2").arg(filename).arg(e));
      }
      source->setSoundClip(soundClip);
      source->play();
    }
  }

  if (!mSoundSourcesMap.contains(key)) {  // this sound was never played
    QString path;
    // check if sound data was streamed from controller
    if (cachedSoundData)
      path = filename;
    // check if the path is absolute
    if (path.isEmpty() && QDir::isAbsolutePath(filename) && QFile::exists(filename))
      path = filename;
    // check if the path is relative to the controller
    if (path.isEmpty() && QFile::exists(mControllerDir + filename))
      path = mControllerDir + filename;
    // check default location for vehicle sounds
    if (path.isEmpty() && QFile::exists(WbStandardPaths::vehicleLibraryPath() + filename))
      path = WbStandardPaths::vehicleLibraryPath() + filename;
    if (path.isEmpty())
      this->warn(
        tr("Sound file '%1' not found. The sound file should be defined relatively to the controller, or absolutely.\n")
          .arg(filename));

    WbSoundSource *source = WbSoundEngine::createSource();
    updateSoundSource(source);
    const QString extension = filename.mid(filename.lastIndexOf('.') + 1).toLower();

    // Use controller streamed sound data if available.
    QBuffer *device = NULL;
    if (cachedSoundData) {
      device = new QBuffer(cachedSoundData);
      device->open(QBuffer::ReadOnly);
    }

    const WbSoundClip *soundClip = WbSoundEngine::sound(path, extension, device, playData.balance(), playData.side());
    delete device;
    device = NULL;

    if (!soundClip) {
      this->warn(tr("Impossible to play '%1'. Make sure the file format is supported (8 or 16 bits, mono or stereo wave).\n")
                   .arg(filename));
      return;
    }
    source->setSoundClip(soundClip);
    source->play();
    mSoundSourcesMap[key] = source;
  }

  WbSoundSource *source = mSoundSourcesMap.value(key, NULL);
  if (source) {
    mPlayingSoundSourcesMap[key] = source;
    if (!source->isPlaying())  // this sound was already played but is over
      source->play();
    source->setLooping(playData.loop());
    source->setGain(playData.volume());
    source->setPitch(playData.pitch());
    if (WbSimulationState::instance()->isPaused() || WbSimulationState::instance()->isStep())
      source->pause();
  }
}

void WbSpeaker::stop(const char *sound) {
  QString key = QString(sound);
  WbSoundSource *source = mSoundSourcesMap.value(key, NULL);
  if (!source) {
    key = QString(sound) + "_left";
    source = mSoundSourcesMap.value(key, NULL);
  }
  if (!source) {
    key = QString(sound) + "_right";
    source = mSoundSourcesMap.value(key, NULL);
  }
  if (source) {
    source->stop();
    WbSoundEngine::deleteSource(source);
    mSoundSourcesMap.remove(key);
  }
  mPlayingSoundSourcesMap.remove(key);
}

void WbSpeaker::stopAll() {
  if (mStreamEmitter)
    mStreamEmitter->clearStream();
  foreach (WbSoundSource *source, mSoundSourcesMap) {
    if (source) {
      source->stop();
      WbSoundEngine::deleteSource(source);
    }
  }
  mSoundSourcesMap.clear();
  mPlayingSoundSourcesMap.clear();
}

void WbSpeaker::updateSoundSource(WbSoundSource *source) {
  source->setPosition(position());
  source->setVelocity(linearVelocity());
  // acoustic axis: +x, as for the other directional devices
  source->setDirection(rotationMatrix() * WbVector3(1, 0, 0));
  source->setSoundLevel(mSoundLevel->value());
  source->setPattern(mPattern);
  source->setOwner(this);
}

WbSpeaker::SoundPlayData::SoundPlayData(QDataStream &stream) : mFile(), mRawData() {
  short size;
  unsigned char loopByte;
  stream >> size;
  QByteArray soundFile(size, Qt::Uninitialized);
  stream.readRawData(soundFile.data(), size);
  mFile = QString(soundFile.constData());

  stream >> mVolume;
  stream >> mPitch;
  stream >> mBalance;
  stream >> mSide;
  stream >> loopByte;
  mLoop = (bool)loopByte;
  stream >> mRawLength;
  if (mRawLength) {
    mRawData.resize(mRawLength);
    stream.readRawData(mRawData.data(), mRawLength);
  }
}
