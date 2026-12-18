// Copyright 1996-2026 Cyberbotics Ltd.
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

#include "WbSimulationWorld.hpp"

#include "WbAcousticEngine.hpp"
#include "WbBoundingSphere.hpp"
#include "WbDownloadManager.hpp"
#include "WbLog.hpp"
#include "WbMassChecker.hpp"
#include "WbNodeOperations.hpp"
#include "WbNodeUtilities.hpp"
#include "WbOdeContact.hpp"
#include "WbOdeContext.hpp"
#include "WbOdeDebugger.hpp"
#include "WbOdeGeomData.hpp"
#include "WbPaintTexture.hpp"
#include "WbPerformanceLog.hpp"
#include "WbPhysicsPlugin.hpp"
#include "WbPreferences.hpp"
#include "WbRadio.hpp"
#include "WbRandom.hpp"
#include "WbRobot.hpp"
#include "WbSimulationCluster.hpp"
#include "WbSimulationState.hpp"
#include "WbSoundEngine.hpp"
#include "WbTemplateManager.hpp"
#include "WbTokenizer.hpp"
#include "WbViewpoint.hpp"
#include "WbWrenRenderingContext.hpp"

#include <QtCore/QCoreApplication>
#include <QtCore/QTimer>
#include <QtCore/QtGlobal>

#include <cassert>

// WEBOTS_REALTIME_CATCHUP_MS: how late a real-time step may be and still be made up for, in milliseconds (0 or unset: the
// step timer is periodic, as in upstream Webots)
static qint64 realTimeCatchUpWindow() {
  static qint64 window = -1;  // [ns]
  if (window < 0) {
    window = 0;
    const QByteArray value = qgetenv("WEBOTS_REALTIME_CATCHUP_MS");
    if (!value.isEmpty()) {
      bool ok = false;
      const double ms = value.toDouble(&ok);
      if (ok && ms >= 0.0 && ms <= 60000.0)
        window = qRound64(ms * 1e6);
      else
        WbLog::warning(QObject::tr("Invalid WEBOTS_REALTIME_CATCHUP_MS value '%1' (expected 0 to 60000 milliseconds): "
                                   "real-time steps are not made up for.")
                         .arg(QString::fromLocal8Bit(value)));
    }
  }
  return window;
}

WbSimulationWorld *WbSimulationWorld::instance() {
  return static_cast<WbSimulationWorld *>(WbWorld::instance());
}

WbSimulationWorld::WbSimulationWorld(WbTokenizer *tokenizer) :
  WbWorld(tokenizer),
  mCluster(NULL),
  mOdeContext(new WbOdeContext()),  // create ODE worlds and spaces
  mPhysicsPlugin(NULL),
  mTimer(new QTimer(this)),
  mRealTimeCatchUp(realTimeCatchUpWindow()),
  mRealTimeDeadline(-1),
  mSimulationHasRunAfterSave(false) {
  if (mWorldLoadingCanceled)
    return;

  emit worldLoadingStatusHasChanged(tr("Downloading assets"));
  emit worldLoadingHasProgressed(0);
  WbDownloadManager::instance()->reset();
  root()->downloadAssets();
  int progress = WbDownloadManager::instance()->progress();
  while (progress < 100) {
    QCoreApplication::processEvents(QEventLoop::WaitForMoreEvents);
    int newProgress = WbDownloadManager::instance()->progress();
    if (newProgress != progress) {
      progress = newProgress;
      emit worldLoadingHasProgressed(progress);
    }
  }

  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->setTimeStep(basicTimeStep());

  WbSimulationState::instance()->resetTime();
  // Reset random seed to ensure reproducible simulations.
  updateRandomSeed();
  updateNumberOfThreads();
  connect(WbPreferences::instance(), &WbPreferences::changedByUser, this, &WbSimulationWorld::updateNumberOfThreads);

  // create clusters and start threads
  mCluster = new WbSimulationCluster(mOdeContext);

  emit worldLoadingStatusHasChanged(tr("Loading plugins (if any)"));
  // see if physics plugin is required
  const QString &physics = worldInfo()->physics();
  if (!physics.isEmpty()) {
    // try to load physics plugin and resolve functions
    mPhysicsPlugin = new WbPhysicsPlugin(physics);
    if (!mPhysicsPlugin->load()) {
      // load has failed: destroy the plugin
      delete mPhysicsPlugin;
      mPhysicsPlugin = NULL;
    }
  }

  setIsLoading(true);
  root()->finalize();
  finalize();
  setIsLoading(false);

  if (mWorldLoadingCanceled)
    return;

  WbMassChecker::instance()->checkMasses();

  emit worldLoadingStatusHasChanged(tr("Initializing plugins (if any)"));

  if (mPhysicsPlugin) {
    mPhysicsPlugin->connectReceiver(worldInfo()->physicsReceiver());
    mPhysicsPlugin->init();
  }

  mCluster->handleInitialCollisions();

  WbPaintTexture::init();
  WbRadio::createAndSetupPluginObjects();

  WbSoundEngine::setWorld(this);

  if (log)
    log->stopMeasure(WbPerformanceLog::LOADING);

  mTimer->setTimerType(Qt::PreciseTimer);
  if (mRealTimeCatchUp > 0) {
    mRealTimeClock.start();
    connect(mTimer, &QTimer::timeout, this, &WbSimulationWorld::realTimeStepTimeout);
  } else
    connect(mTimer, &QTimer::timeout, this, &WbSimulationWorld::triggerStepFromTimer);
  const WbSimulationState *const s = WbSimulationState::instance();
  connect(s, &WbSimulationState::rayTracingEnabled, this, &WbSimulationWorld::rayTracingEnabled);
  connect(s, &WbSimulationState::modeChanged, this, &WbSimulationWorld::modeChanged);
  modeChanged();
  connect(this, &WbSimulationWorld::physicsStepStarted, s, &WbSimulationState::physicsStepStarted);
  connect(this, &WbSimulationWorld::physicsStepEnded, s, &WbSimulationState::physicsStepEnded);
  connect(this, &WbSimulationWorld::cameraRenderingStarted, s, &WbSimulationState::cameraRenderingStarted);
  connect(worldInfo(), &WbWorldInfo::optimalThreadCountChanged, this, &WbSimulationWorld::updateNumberOfThreads);
  connect(worldInfo(), &WbWorldInfo::randomSeedChanged, this, &WbSimulationWorld::updateRandomSeed);

  if (WbTokenizer::worldFileVersion() < WbVersion(2021, 1, 1))
    WbLog::info(tr("You are using a world from an old version of Webots. The backwards compability algorithm will try to "
                   "convert it. Refer to the wiki for more information: "
                   "https://cyberbotics.com/doc/guide/upgrading-webots"));

  WbNodeUtilities::fixBackwardCompatibility(WbWorld::instance()->root());
}

WbSimulationWorld::~WbSimulationWorld() {
  setIsCleaning(true);

  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->worldClosed(fileName(), logWorldMetrics());

  delete mTimer;

  WbPaintTexture::cleanup();
  WbSoundEngine::setWorld(NULL);

  // this must be done before deleting mCluster, because ODE
  // objects must be still existing during webots_physics_cleanup()
  delete mPhysicsPlugin;

  // this will destroy all the geoms and bodies
  // this must be done before deleting the space and world (right below)
  root()->deleteAllChildren();

  // this must be called after the nodes have been destroyed
  delete mCluster;

  // delete (spaces, worlds) etc.
  delete mOdeContext;

  mAddedNode.clear();

  setIsCleaning(false);
}

void WbSimulationWorld::step() {
  WbPerformanceLog *log = WbPerformanceLog::instance();
  if (log)
    log->stepChanged();

  const double timeStep = basicTimeStep();

  if (mRealTimeCatchUp > 0 && WbSimulationState::instance()->isRealTime())
    scheduleNextRealTimeStep(timeStep);
  // Update the timer's timestep if it's been changed
  else if (timeStep != mOldTimeStep && WbSimulationState::instance()->isRealTime()) {
    mOldTimeStep = timeStep;
    mTimer->start(timeStep);
  }

  emit physicsStepStarted();

  if (log)
    log->startMeasure(WbPerformanceLog::PRE_PHYSICS_STEP);
  mOdeContacts.clear();
  const int size = mImmersionGeoms.size();
  for (int i = 0; i < size; ++i)
    dImmersionOutlineDestroy(mImmersionGeoms.at(i).outline);
  mImmersionGeoms.clear();

  foreach (WbRobot *const robot, robots()) {
    if (robots().contains(robot))  // the 'processImmediateMessages' of another robot may have removed/regenerated this robot
      robot->processImmediateMessages();
  }

  // TODO: this should be removed using the WbSimulationState::signals
  const QList<WbSolid *> &l = topSolids();
  foreach (WbSolid *const solid, l)
    solid->prePhysicsStep(timeStep);

  WbPaintTexture::prePhysicsStep(timeStep);

  if (mPhysicsPlugin)
    mPhysicsPlugin->step();

  WbRadio::runPlugin(timeStep);

  // bodies paused by a Supervisor stay disabled and at rest, also if they were created or enabled since the last step
  if (WbSolid::isAnyPhysicsPausedBySupervisor())
    WbSolid::holdPhysicsPausedBodies();

  if (log) {
    log->stopMeasure(WbPerformanceLog::PRE_PHYSICS_STEP);
    log->startMeasure(WbPerformanceLog::PHYSICS_STEP);
  }
  mCluster->step();
  if (log) {
    log->stopMeasure(WbPerformanceLog::PHYSICS_STEP);
    log->startMeasure(WbPerformanceLog::POST_PHYSICS_STEP);
  }

  WbSoundEngine::updateAfterPhysicsStep();

  WbOdeDebugger::instance()->step();

  // give a chance to read the dJointFeedback structs
  if (mPhysicsPlugin)
    mPhysicsPlugin->stepEnd();

  // call postPhysicsStep on all Solids to assign new coordinates
  foreach (WbSolid *const solid, l)
    solid->postPhysicsStep();

  // render the simulated sound field of [t, t + timeStep) for all microphones (no-op without enabled microphones)
  WbAcousticEngine::step(WbSimulationState::instance()->time(), timeStep);

  emit physicsStepEnded();

  if (mResetRequested) {
    WbWorld::instance()->reset(false);
    emit resetRequested(false);
  }

  WbSimulationState::instance()->increaseTime(timeStep);
  viewpoint()->updateFollowUp();

  if (log)
    log->stopMeasure(WbPerformanceLog::POST_PHYSICS_STEP);

  // update camera textures before main rendering
  const QList<WbRobot *> robotList = robots();
  for (int i = 0; i < robots().size(); ++i) {
    WbRobot *robot = robotList[i];
    if (robot->isControllerStarted())
      robot->renderCameras();
  }

  if (!mSimulationHasRunAfterSave) {
    mSimulationHasRunAfterSave = true;
    emit simulationStartedAfterSave(true);
  }
}

void WbSimulationWorld::scheduleNextRealTimeStep(double timeStep) {
  // The periodic step timer drops the ticks which come while a step is late (QTimer reschedules a tick missed by more
  // than one period from now, and a tick which comes while a step waits for a controller is absorbed by that step), so
  // the time lost is never made up for. Instead, the step n of a schedule is due at t0 + n * timeStep: a late step is
  // followed by the next one immediately, until the simulation is on time again. A step later than the catch-up window
  // (first step, long stall) starts a new schedule instead, so that there is never a burst of steps; any change of mode
  // (pause, step, fast, reset, reload) and of the basic time step starts a new schedule too.
  const qint64 now = mRealTimeClock.nsecsElapsed();
  if (timeStep != mOldTimeStep) {
    mOldTimeStep = timeStep;
    mRealTimeDeadline = -1;
  }
  if (mRealTimeDeadline < 0 || now - mRealTimeDeadline > mRealTimeCatchUp)
    mRealTimeDeadline = now;  // this step is on time
  mRealTimeDeadline += qRound64(timeStep * 1e6);
  // the timer starts the next step when it is due, never earlier, or as soon as possible if it is already due
  const qint64 wait = mRealTimeDeadline - now;
  mTimer->start(wait > 0 ? static_cast<int>((wait + 999999) / 1000000) : 0);
}

void WbSimulationWorld::realTimeStepTimeout() {
  // in real-time mode, the single-shot timer is armed for the next step by scheduleNextRealTimeStep(): until then, e.g.
  // while this step waits for a controller, it polls at the basic time step like the periodic timer
  if (mTimer->isSingleShot())
    mTimer->start(static_cast<int>(basicTimeStep()));
  triggerStepFromTimer();
}

void WbSimulationWorld::pauseStepTimer() {
  mTimer->stop();
}

void WbSimulationWorld::restartStepTimer() {
  const WbSimulationState::Mode mode = WbSimulationState::instance()->mode();
  if (!mTimer->isActive() && (mode == WbSimulationState::REALTIME || mode == WbSimulationState::FAST)) {
    if (mRealTimeCatchUp > 0 && mode == WbSimulationState::REALTIME) {
      // stopped while waiting for an extern controller: a new real-time schedule starts at the next step
      mRealTimeDeadline = -1;
      mTimer->start(static_cast<int>(basicTimeStep()));
    } else
      mTimer->start();
  }
}

void WbSimulationWorld::slowDownFastStepTimer() {
  // the waiting step is executed as soon as a controller request arrives (see
  // WbControlledWorld::waitForControllersWhileRunning()): the timer only remains as a safety net
  const int interval = qMax(1, qRound(basicTimeStep()));
  if (WbSimulationState::instance()->isFast() && mTimer->isActive() && mTimer->interval() != interval)
    mTimer->start(interval);
}

void WbSimulationWorld::restoreFastStepTimer() {
  if (!WbSimulationState::instance()->isFast() || mTimer->interval() == 0)
    return;
  if (mTimer->isActive())
    mTimer->start(0);
  else
    mTimer->setInterval(0);  // e.g. stopped while waiting for an extern controller: restartStepTimer() keeps the interval
}

void WbSimulationWorld::modeChanged() {
  WbPerformanceLog *log = WbPerformanceLog::instance();
  const double timeStep = basicTimeStep();

  const WbSimulationState::Mode mode = WbSimulationState::instance()->mode();
  if (mRealTimeCatchUp > 0) {
    // the next real-time step starts a new schedule
    mRealTimeDeadline = -1;
    if (mode != WbSimulationState::REALTIME && mTimer->isSingleShot()) {
      // leaving the real-time mode: the periodic timer, at the basic time step if it keeps running (step mode)
      mTimer->setSingleShot(false);
      if (mTimer->isActive())
        mTimer->start(timeStep);
    }
  }
  switch (mode) {
    case WbSimulationState::PAUSE:
      mTimer->stop();
      WbSoundEngine::setPause(true);
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      if (log)
        log->stopMeasure(WbPerformanceLog::SPEED_FACTOR);
      break;
    case WbSimulationState::STEP:
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      break;
    case WbSimulationState::REALTIME:
      WbSoundEngine::setPause(false);
      WbSoundEngine::setMute(WbPreferences::instance()->value("Sound/mute").toBool());
      mOldTimeStep = timeStep;
      if (mRealTimeCatchUp > 0)
        mTimer->setSingleShot(true);  // armed for each step by scheduleNextRealTimeStep()
      mTimer->start(timeStep);
      break;
    case WbSimulationState::FAST:
      WbSoundEngine::setPause(false);
      WbSoundEngine::setMute(true);
      mTimer->start(0);  // the 0 argument here is important, don't remove it
      break;
    case WbSimulationState::NONE:
      assert(false);
      break;
  }
}

void WbSimulationWorld::propagateBoundingObjectMaterialUpdate(bool onMenuAction) {
  const QList<WbSolid *> &l = topSolids();
  foreach (WbSolid *const solid, l)
    solid->propagateBoundingObjectMaterialUpdate(onMenuAction);
}

void WbSimulationWorld::checkNeedForBoundingMaterialUpdate() {
  const WbWrenRenderingContext *const context = WbWrenRenderingContext::instance();
  const int showAllBoundingObjects = context->isOptionalRenderingEnabled(WbWrenRenderingContext::VF_ALL_BOUNDING_OBJECTS);

  if (!showAllBoundingObjects && !WbSimulationState::instance()->isRendering())
    return;

  if (showAllBoundingObjects && WbSimulationState::instance()->isRendering()) {
    connect(this, &WbSimulationWorld::physicsStepEnded, this, &WbSimulationWorld::propagateBoundingObjectUpdate,
            Qt::UniqueConnection);
    propagateBoundingObjectMaterialUpdate(true);
  } else
    disconnect(this, &WbSimulationWorld::physicsStepEnded, this, &WbSimulationWorld::propagateBoundingObjectUpdate);
}

void WbSimulationWorld::rayTracingEnabled() {
  WbBoundingSphere::enableUpdates(true, root()->boundingSphere());
}

void WbSimulationWorld::updateNumberOfThreads() {
  int numberOfthreads =
    qMin(WbPreferences::instance()->value("General/numberOfThreads", 1).toInt(), WbWorld::instance()->optimalThreadCount());
  mOdeContext->setNumberOfThreads(numberOfthreads);
}

void WbSimulationWorld::updateRandomSeed() {
  assert(worldInfo());
  int seed = worldInfo()->randomSeed();
  if (seed < 0)
    seed = QDateTime::currentMSecsSinceEpoch() + QCoreApplication::applicationPid();
  WbRandom::setSeed(seed);  // Webots random seed
  dRandSetSeed(seed);       // ODE random seed
}

void WbSimulationWorld::storeLastSaveTime() {
  mSimulationHasRunAfterSave = false;
}

bool WbSimulationWorld::simulationHasRunAfterSave() {
  return mSimulationHasRunAfterSave;
}

void WbSimulationWorld::reset(bool restartControllers) {
  WbWorld::reset(restartControllers);
  WbSimulationState::instance()->pauseSimulation();
  WbSimulationState::instance()->resetTime();
  WbTemplateManager::instance()->blockRegeneration(true);
  if (mPhysicsPlugin && mPhysicsPlugin->isLoaded())
    mPhysicsPlugin->cleanup();
  foreach (WbNode *node, mAddedNode) {
    if (mAddedNode.contains(node))  // the node may already have been remove if it is a children of another previously removed
      WbNodeOperations::instance()->deleteNode(node, true);
  }
  mAddedNode.clear();
  root()->reset("__init__");
  WbTemplateManager::instance()->blockRegeneration(false);
  mImmersionGeoms.clear();
  mCluster->handleInitialCollisions();
  dImmersionLinkGroupEmpty(mCluster->immersionLinkGroup());
  WbSoundEngine::stopAllSources();
  if (restartControllers) {
    foreach (WbRobot *const robot, robots()) {
      if (robot->isControllerStarted())
        robot->restartController();
    }
  }
  updateRandomSeed();
  if (WbDownloadManager::instance()->progress() == 100)
    WbSimulationState::instance()->resumeSimulation();
  if (mPhysicsPlugin)
    mPhysicsPlugin->init();
  storeLastSaveTime();
  setModified(false);
}

void WbSimulationWorld::storeAddedNodeIfNeeded(WbNode *node) {
  mAddedNode << node;
  connect(node, &QObject::destroyed, this, &WbSimulationWorld::removeNodeFromAddedNodeList);
}

void WbSimulationWorld::removeNodeFromAddedNodeList(const QObject *node) {
  const WbNode *n = static_cast<const WbNode *>(node);
  mAddedNode.removeAll(n);
}

bool WbSimulationWorld::saveAs(const QString &fileName) {
  mAddedNode.clear();
  return WbWorld::saveAs(fileName);
}
