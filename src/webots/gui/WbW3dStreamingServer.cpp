// Copyright 1996-2026 Cyberbotics Ltd.
// Copyright 2026 neuralmimicry (simulated sound streamed to web clients).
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

#include "WbW3dStreamingServer.hpp"

#include "WbAcousticEngine.hpp"
#include "WbAnimationRecorder.hpp"
#include "WbHttpReply.hpp"
#include "WbNodeOperations.hpp"
#include "WbProject.hpp"
#include "WbSFRotation.hpp"
#include "WbSFVector3.hpp"
#include "WbSimulationState.hpp"
#include "WbTemplateManager.hpp"
#include "WbViewpoint.hpp"
#include "WbWorld.hpp"

#include <QtCore/QFileInfo>
#include <QtCore/QStringList>
#include <QtCore/QtEndian>
#include <QtWebSockets/QWebSocket>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

WbW3dStreamingServer::WbW3dStreamingServer() : WbTcpServer(true), mW3dWorldGenerationTime(-1.0) {
}

WbW3dStreamingServer::~WbW3dStreamingServer() {
  while (!mAudioClients.isEmpty())
    removeAudioClient(mAudioClients.first()->socket);
  if (WbAnimationRecorder::isInstantiated())
    WbAnimationRecorder::instance()->cleanupFromStreamingServer();
}

void WbW3dStreamingServer::start(int port) {
  if (WbWorld::instance()) {
    try {
      WbAnimationRecorder::instance()->initFromStreamingServer();
    } catch (const QString &e) {
      WbLog::error(tr("Error when initializing the animation recorder: %1").arg(e));
      return;
    }
  }
  WbTcpServer::start(port);
}

void WbW3dStreamingServer::stop() {
  // Test that the animation recorder is instantiated.
  // Otherwise, the instance() call can wrongly recreate an instance of the
  // animation recorder in the cleanup routines.
  if (WbAnimationRecorder::isInstantiated())
    WbAnimationRecorder::instance()->cleanupFromStreamingServer();
  WbTcpServer::stop();
}

void WbW3dStreamingServer::create(int port) {
  WbTcpServer::create(port);
  generateW3dWorld();
}

bool WbW3dStreamingServer::sendTcpRequestReply(const QString &url, const QString &etag, const QString &host,
                                               QTcpSocket *socket) {
  const QString decodedUrl = QUrl::fromPercentEncoding(url.toUtf8());
  // the files of the project directory are served whatever their extension, but no file out of it
  const QString filePath = filePathInDirectory(WbProject::current()->dir().absolutePath(), decodedUrl);
  if (filePath.isEmpty() || !QFileInfo::exists(filePath))
    return WbTcpServer::sendTcpRequestReply(url, etag, host, socket);
  socket->write(WbHttpReply::forgeFileReply(filePath, etag, host, decodedUrl));
  return true;
}

void WbW3dStreamingServer::processTextMessage(QString message) {
  if (message.startsWith("w3d")) {
    QWebSocket *client = qobject_cast<QWebSocket *>(sender());
    WbLog::info(tr("Streaming server: Client set mode to W3D."));
    mPauseTimeout = message.endsWith(";broadcast") ? -1 : 0;
    if (!WbWorld::instance()->isLoading()) {
      startW3dStreaming(client);
      sendToClients();  // send possible buffered messages
    }
    // else streaming is started once the world loading is completed
    return;
  } else if (message == "reset") {
    // reset nodes visibility
    QWebSocket *client = qobject_cast<QWebSocket *>(sender());
    foreach (const WbBaseNode *node, WbWorld::instance()->viewpoint()->getInvisibleNodes())
      client->sendTextMessage(QString("visibility:%1:1").arg(node->uniqueId()));
    resetSimulation();
    const QString &state = WbAnimationRecorder::instance()->computeUpdateData(true);
    if (!state.isEmpty()) {
      foreach (QWebSocket *c, mWebSocketClients)
        sendWorldStateToClient(c, state);
    }
    sendToClients("reset finished");
    return;
  } else if (message.startsWith("audio:")) {
    processAudioMessage(qobject_cast<QWebSocket *>(sender()), message.mid(6));
    return;
  } else if (message.startsWith("mjpeg: ")) {
    WbLog::error(tr("Streaming server received unsupported MJPEG message: '%1'. You should run Webots with the "
                    "'--stream=\"mode=mjpeg\"' command line option.")
                   .arg(message));
    return;
  }
  WbTcpServer::processTextMessage(message);
}

void WbW3dStreamingServer::startW3dStreaming(QWebSocket *client) {
  try {
    if (WbWorld::instance()->isModified() || mW3dWorldGenerationTime != WbSimulationState::instance()->time())
      generateW3dWorld();
    sendWorldToClient(client);
    // send the current simulation state to the newly connected client
    const QString &stateMessage = simulationStateString();
    if (!stateMessage.isEmpty())
      client->sendTextMessage(stateMessage);
  } catch (const QString &e) {
    WbLog::error(tr("Streaming server: Cannot send world date to client [%1] because: %2.").arg(clientToId(client)).arg(e));
  }
}

void WbW3dStreamingServer::sendUpdatePackageToClients() {
  sendAudioToClients();
  if (mWebSocketClients.size() > 0) {
    const qint64 currentTime = QDateTime::currentMSecsSinceEpoch();
    if (mLastUpdateTime < 0.0 || currentTime - mLastUpdateTime >= 1000.0 / WbWorld::instance()->worldInfo()->fps()) {
      const QString &state = WbAnimationRecorder::instance()->computeUpdateData(false);
      if (!state.isEmpty()) {
        foreach (QWebSocket *c, mWebSocketClients) {
          sendWorldStateToClient(c, state);
          pauseClientIfNeeded(c);
        }
      }
      mLastUpdateTime = currentTime;
    }
  }
}

bool WbW3dStreamingServer::prepareWorld() {
  try {
    generateW3dWorld();
    foreach (QWebSocket *c, mWebSocketClients)
      sendWorldToClient(c);
    WbAnimationRecorder::instance()->initFromStreamingServer();
  } catch (const QString &e) {
    WbLog::error(tr("Error when reloading world: %1.").arg(e));
    destroy();
    return false;
  }

  return true;
}

void WbW3dStreamingServer::deleteWorld() {
  if (!isActive())
    return;
  WbAnimationRecorder::instance()->cleanupFromStreamingServer();
  WbTcpServer::deleteWorld();
}

void WbW3dStreamingServer::propagateNodeAddition(WbNode *node) {
  if (!isActive() || WbWorld::instance() == NULL)
    return;

  if (node->isProtoParameterNode()) {
    // PROTO parameter nodes are not exported to W3D or transmitted to webots.min.js
    foreach (WbNode *nodeInstance, node->protoParameterNodeInstances())
      propagateNodeAddition(nodeInstance);
    return;
  }

  WbTcpServer::propagateNodeAddition(node);

  const WbBaseNode *baseNode = static_cast<WbBaseNode *>(node);
  if (baseNode && baseNode->isInBoundingObject())
    return;

  if (!mWebSocketClients.isEmpty()) {
    QString nodeString;
    WbWriter writer(&nodeString, node->modelName() + ".w3d");
    node->write(writer);

    foreach (QWebSocket *c, mWebSocketClients)
      // add root <nodes> element to handle correctly multiple root elements like in case of PBRAppearance node.
      c->sendTextMessage(QString("node:%1:<nodes>%2</nodes>").arg(node->parentNode()->uniqueId()).arg(nodeString));
  }
}

void WbW3dStreamingServer::propagateNodeDeletion(WbNode *node) {
  if (!isActive() || WbWorld::instance() == NULL)
    return;

  WbTcpServer::propagateNodeDeletion(node);
  if (node->isProtoParameterNode())
    node = static_cast<const WbBaseNode *>(node)->getFirstFinalizedProtoInstance();

  foreach (QWebSocket *c, mWebSocketClients)
    c->sendTextMessage(QString("delete:%1").arg(node->uniqueId()));
}

void WbW3dStreamingServer::generateW3dWorld() {
  const WbWorld *world = WbWorld::instance();
  if (!world)
    return;

  QString worldString;
  WbWriter writer(&worldString, QFileInfo(world->fileName()).baseName() + ".w3d");
  world->write(writer);
  mW3dWorld = worldString;
  mW3dWorldGenerationTime = WbSimulationState::instance()->time();
  mLastUpdateTime = -1.0;
}

void WbW3dStreamingServer::sendWorldToClient(QWebSocket *client) {
  // when streaming, the world must be sent first so that asset URL can be computed relative to it
  WbTcpServer::sendWorldToClient(client);

  const qint64 ret = client->sendTextMessage(QString("model:") + mW3dWorld);
  if (ret < mW3dWorld.size())
    throw tr("Cannot send the entire world");

  const QString &state = WbAnimationRecorder::instance()->computeUpdateData(true);
  if (!state.isEmpty())
    sendWorldStateToClient(client, state);

  const QList<WbRobot *> &robots = WbWorld::instance()->robots();
  foreach (const WbRobot *robot, robots)
    WbTcpServer::sendRobotWindowInformation(client, robot);

  client->sendTextMessage("scene load completed");
}

void WbW3dStreamingServer::sendWorldStateToClient(QWebSocket *client, const QString &state) const {
  client->sendTextMessage(QString("application/json:") + state);
}

// Simulated sound for web clients. A client (the W3D viewer's socket or a separate one) sends
//   "audio:on[;rate=<Hz>]"  a stereo listener for this client: two subcardioid ears 18 cm apart, axes +-90 degrees
//   "audio:pose:x,y,z,fx,fy,fz,ux,uy,uz"  listener position, forward and up vectors (world frame), e.g. the browser camera
//   "audio:pose:viewpoint"  follow the world Viewpoint (default)
//   "audio:off"
// and receives binary frames, all little endian: "WBAU", uint32 version (1), uint32 sample rate, uint32 channels (2),
// uint32 frames, uint32 reserved, double simulation time of the first frame [ms], int64 global index of the first
// frame, then frames x channels int16 samples, interleaved (left, right). Sensitivity: -20 dBFS for 1 Pa rms.
void WbW3dStreamingServer::processAudioMessage(QWebSocket *client, const QString &message) {
  if (!client)
    return;
  AudioClient *audio = NULL;
  for (AudioClient *a : mAudioClients) {
    if (a->socket == client)
      audio = a;
  }
  if (message.startsWith("on")) {
    int rate = 24000;
    const int index = message.indexOf("rate=");
    if (index >= 0)
      rate = qBound(8000, message.mid(index + 5).toInt(), 48000);
    if (!audio) {
      audio = new AudioClient;
      audio->socket = client;
      audio->followViewpoint = true;
      for (int i = 0; i < 2; ++i) {
        audio->ears[i] = WbAcousticEngine::createReceiver();
        audio->ears[i]->setPattern(WbAcousticPattern::fromName("subcardioid"));
        audio->ears[i]->setSensitivity(-20.0);
      }
      mAudioClients << audio;
      connect(client, &QWebSocket::disconnected, this, [this, client]() { removeAudioClient(client); });
      WbLog::info(tr("Streaming server: client [%1] listens to the simulated sound.").arg(clientToId(client)));
    }
    audio->rate = rate;
    for (int i = 0; i < 2; ++i) {
      audio->ears[i]->setEnabled(false);  // restart both ears together: their samples stay aligned
      audio->ears[i]->setSampleRate(rate);
    }
    // the ears are enabled with their pose on the next update
  } else if (message == "off")
    removeAudioClient(client);
  else if (message.startsWith("pose:") && audio) {
    const QString pose = message.mid(5);
    if (pose == "viewpoint") {
      audio->followViewpoint = true;
      return;
    }
    const QStringList values = pose.split(',');
    if (values.size() != 9)
      return;
    double v[9];
    for (int i = 0; i < 9; ++i) {
      bool ok;
      v[i] = values[i].toDouble(&ok);
      if (!ok || !std::isfinite(v[i]))
        return;
    }
    audio->position = WbVector3(v[0], v[1], v[2]);
    audio->forward = WbVector3(v[3], v[4], v[5]);
    audio->up = WbVector3(v[6], v[7], v[8]);
    if (audio->forward.length() < 1e-9 || audio->up.length() < 1e-9)
      return;
    audio->forward.normalize();
    audio->up.normalize();
    audio->followViewpoint = false;
  }
}

void WbW3dStreamingServer::removeAudioClient(QWebSocket *client) {
  for (int i = 0; i < mAudioClients.size(); ++i) {
    AudioClient *audio = mAudioClients[i];
    if (audio->socket != client)
      continue;
    for (int j = 0; j < 2; ++j)
      WbAcousticEngine::destroyReceiver(audio->ears[j]);
    mAudioClients.removeAt(i);
    delete audio;
    return;
  }
}

void WbW3dStreamingServer::sendAudioToClients() {
  if (mAudioClients.isEmpty())
    return;
  const WbWorld *world = WbWorld::instance();
  const WbViewpoint *viewpoint = world ? world->viewpoint() : NULL;
  for (AudioClient *audio : mAudioClients) {
    if (audio->followViewpoint) {
      if (!viewpoint)
        continue;
      audio->position = viewpoint->position()->value();
      audio->forward = viewpoint->orientation()->value().direction();
      audio->up = viewpoint->orientation()->value().up();
    }
    WbVector3 left = audio->up.cross(audio->forward);
    if (left.length() < 1e-9)
      continue;
    left.normalize();
    audio->ears[0]->setPose(audio->position + 0.09 * left, left);
    audio->ears[1]->setPose(audio->position - 0.09 * left, -left);
    if (!audio->ears[0]->isEnabled()) {
      audio->ears[0]->setEnabled(true);
      audio->ears[1]->setEnabled(true);
      continue;
    }

    const int pending = std::min(audio->ears[0]->pendingCount(), audio->ears[1]->pendingCount());
    if (pending < audio->rate / 50)  // frames of 20 ms or more
      continue;
    const int64_t first = audio->ears[0]->nextSampleIndex() - audio->ears[0]->pendingCount();
    std::vector<float> samples[2];
    audio->ears[0]->takePending(samples[0]);
    audio->ears[1]->takePending(samples[1]);
    const int frames = (int)std::min(samples[0].size(), samples[1].size());
    QByteArray message(40 + 4 * frames, Qt::Uninitialized);
    char *p = message.data();
    memcpy(p, "WBAU", 4);
    qToLittleEndian<quint32>(1, p + 4);
    qToLittleEndian<quint32>((quint32)audio->rate, p + 8);
    qToLittleEndian<quint32>(2, p + 12);
    qToLittleEndian<quint32>((quint32)frames, p + 16);
    qToLittleEndian<quint32>(0, p + 20);
    const double time = 1000.0 * first / audio->rate;
    quint64 timeBits;
    memcpy(&timeBits, &time, 8);
    qToLittleEndian<quint64>(timeBits, p + 24);
    qToLittleEndian<qint64>(first, p + 32);
    for (int k = 0; k < frames; ++k) {
      for (int c = 0; c < 2; ++c) {
        const double v = std::max(-1.0, std::min(1.0, (double)samples[c][k]));
        qToLittleEndian<qint16>((qint16)std::lround(v * 32767.0), p + 40 + 4 * k + 2 * c);
      }
    }
    audio->socket->sendBinaryMessage(message);
  }
}
