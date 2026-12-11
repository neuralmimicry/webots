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

#ifndef WB_ACOUSTIC_BRIDGE_HPP
#define WB_ACOUSTIC_BRIDGE_HPP

//
// Description: hook to exchange emitted sound between Webots processes that simulate parts of one world
//              (distributed physics, see docs/reference/acoustics.md, "Distributed worlds").
//
// Every step, after the local sources have been rendered, WbAcousticEngine calls publish() with the block each local
// source emitted (its pre-propagation signal, in pascals at 1 m, at every active receiver rate) and its pose.
// Before the receivers are rendered, it calls collect(); the bridge returns the blocks emitted by sources owned by
// other processes. The engine keeps one ghost emitter per remote id and writes each remote block into the ghost's
// history, shifted by Acoustics.bridgeLatency, so that a block arriving up to that late is still mixed without a gap.
// Remote sources are then propagated to local receivers exactly like local ones. No transport is implemented here.
//

#include "WbVector3.hpp"

#include <cstdint>
#include <vector>

class WbAcousticBridge {
public:
  struct Emission {
    uint64_t id;            // globally unique source id (process id in the high bits)
    WbVector3 position;     // world coordinates at the end of the block
    WbVector3 direction;    // acoustic axis
    double pattern;         // polar pattern coefficient a, g = a + (1 - a) cos(theta)
    int rate;               // Hz
    int64_t firstSample;    // global index (simulation time * rate) of samples[0]
    const float *samples;   // pascals at 1 m on axis; valid during the call (publish) or until the next collect()
    int count;
  };

  virtual ~WbAcousticBridge() {}
  // local emissions of the step [t0, t1) in milliseconds
  virtual void publish(double t0, double t1, const std::vector<Emission> &local) = 0;
  // remote emissions available now (any time stamps)
  virtual void collect(double t0, double t1, std::vector<Emission> &remote) = 0;
};

#endif
