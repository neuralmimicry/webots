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

#ifndef WB_W3D_STREAMING_SERVER_HPP
#define WB_W3D_STREAMING_SERVER_HPP

#include "WbTcpServer.hpp"

#include <QtCore/QHash>

#include "WbVector3.hpp"

class WbAcousticReceiver;

class WbW3dStreamingServer : public WbTcpServer {
  Q_OBJECT

public:
  WbW3dStreamingServer();
  ~WbW3dStreamingServer() override;

private slots:
  void propagateNodeAddition(WbNode *node) override;
  void start(int port) override;
  void stop() override;
  void sendUpdatePackageToClients() override;
  void processTextMessage(QString) override;

  void propagateNodeDeletion(WbNode *node) override;

private:
  void create(int port) override;
  bool sendTcpRequestReply(const QString &url, const QString &etag, const QString &host, QTcpSocket *socket) override;
  bool prepareWorld() override;
  void deleteWorld() override;
  void sendWorldToClient(QWebSocket *client) override;

  // simulated sound for web clients ("audio:" text messages, binary PCM frames, see docs/reference/acoustics.md)
  struct AudioClient {
    QWebSocket *socket;
    WbAcousticReceiver *ears[2];  // left, right
    int rate;
    bool followViewpoint;
    WbVector3 position, forward, up;
  };
  void processAudioMessage(QWebSocket *client, const QString &message);
  void removeAudioClient(QWebSocket *client);
  void sendAudioToClients();
  QList<AudioClient *> mAudioClients;

  void startW3dStreaming(QWebSocket *client);
  void generateW3dWorld();
  void sendWorldStateToClient(QWebSocket *client, const QString &state) const;

  QString mW3dWorld;
  double mW3dWorldGenerationTime;

  qint64 mLastUpdateTime;
};

#endif
