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

// Determinism check for WEBOTS_ODE_ISLAND_THREADS: steps a world of several articulated robots that fall, collide
// with the ground and with each other, then prints a digest of every body's state (raw bytes). The digest must be
// the same for every thread count. Also prints how many island worker threads exist and whether they ran, so that a
// threaded run cannot pass by silently stepping serially.
//
//   g++ -O2 -std=c++11 -I include/ode src/ode/tests/island_threads.cpp -L lib/webots -lode
//     -Wl,-rpath,"$PWD/lib/webots" -o island_threads
//   for t in 1 2 4; do WEBOTS_ODE_ISLAND_THREADS=$t ./island_threads; done
//
// Output: "digest <hex> steps <n> bodies <n> workers <n> worker_cpu_ticks <n> messages <n>".

#include <ode/ode.h>

#include <dirent.h>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

const int kRobots = 6;
const int kLinks = 10;
const int kSteps = 1500;
const dReal kTimeStep = 0.008;
const int kMaxContacts = 10;

dWorldID world;
dSpaceID space;
dJointGroupID contacts;
std::vector<dBodyID> bodies;
std::vector<dJointID> motors;
int messageCount = 0;

void countMessage(int, const char *, va_list) {
  ++messageCount;
}

void nearCallback(void *, dGeomID g1, dGeomID g2) {
  dBodyID b1 = dGeomGetBody(g1), b2 = dGeomGetBody(g2);
  if (b1 && b2 && dAreConnectedExcluding(b1, b2, dJointTypeContact))
    return;
  dContact contact[kMaxContacts];
  const int n = dCollide(g1, g2, kMaxContacts, &contact[0].geom, sizeof(dContact));
  for (int i = 0; i < n; ++i) {
    contact[i].surface.mode = dContactApprox1 | dContactSoftCFM | dContactSoftERP;
    contact[i].surface.mu = 0.8;
    contact[i].surface.soft_cfm = 1e-4;
    contact[i].surface.soft_erp = 0.4;
    dJointID c = dJointCreateContact(world, contacts, &contact[i]);
    dJointAttach(c, b1, b2);
  }
}

// One robot: a chain of boxes joined by motorised hinges, dropped at (x, y) with a tilt, so that it lands on the
// ground and its neighbours.
void createRobot(int robot) {
  const dReal x = 0.45 * robot, y = 0.07 * (robot % 3), z = 0.6 + 0.05 * robot;
  dBodyID previous = 0;
  for (int link = 0; link < kLinks; ++link) {
    dBodyID b = dBodyCreate(world);
    dMass m;
    dMassSetBox(&m, 400.0 + 25.0 * link, 0.06, 0.06, 0.09);
    dBodySetMass(b, &m);
    dBodySetPosition(b, x + 0.02 * link, y, z + 0.1 * link);
    dMatrix3 R;
    dRFromAxisAndAngle(R, 1.0, 0.3 * robot, 0.0, 0.2 + 0.1 * link);
    dBodySetRotation(b, R);
    dGeomID g = dCreateBox(space, 0.06, 0.06, 0.09);
    dGeomSetBody(g, b);
    if (link % 3 == 1) {
      // An offset geom: dGeomMoved marks its pose as needing a recompute.
      dGeomID s = dCreateSphere(space, 0.035);
      dGeomSetBody(s, b);
      dGeomSetOffsetPosition(s, 0.0, 0.04, 0.0);
    }
    if (previous) {
      dJointID h = dJointCreateHinge(world, 0);
      dJointAttach(h, previous, b);
      dJointSetHingeAnchor(h, x + 0.02 * link, y, z + 0.1 * link - 0.05);
      dJointSetHingeAxis(h, link % 2 ? 1.0 : 0.0, link % 2 ? 0.0 : 1.0, 0.0);
      dJointSetHingeParam(h, dParamLoStop, -1.2);
      dJointSetHingeParam(h, dParamHiStop, 1.2);
      dJointSetHingeParam(h, dParamFMax, 30.0);
      if (link % 4 == 0) {
        static dJointFeedback feedback[kRobots * kLinks];
        dJointSetFeedback(h, &feedback[robot * kLinks + link]);
      }
      motors.push_back(h);
    }
    bodies.push_back(b);
    previous = b;
  }
}

void hashBytes(uint64_t &h, const void *data, size_t size) {
  const unsigned char *p = static_cast<const unsigned char *>(data);
  for (size_t i = 0; i < size; ++i) {
    h ^= p[i];
    h *= 1099511628211ull;
  }
}

// Island workers and the CPU ticks they used, from /proc/self/task/*/{comm,stat}.
void islandWorkers(int &workers, long &ticks) {
  workers = 0;
  ticks = 0;
  DIR *dir = opendir("/proc/self/task");
  if (!dir)
    return;
  while (struct dirent *entry = readdir(dir)) {
    if (entry->d_name[0] == '.')
      continue;
    const std::string task = std::string("/proc/self/task/") + entry->d_name;
    char comm[64] = {0};
    FILE *f = fopen((task + "/comm").c_str(), "r");
    if (!f)
      continue;
    const bool ok = fgets(comm, sizeof(comm), f) != NULL;
    fclose(f);
    if (!ok || strncmp(comm, "ode-island-", 11) != 0)
      continue;
    ++workers;
    f = fopen((task + "/stat").c_str(), "r");
    if (!f)
      continue;
    char stat[1024] = {0};
    if (fgets(stat, sizeof(stat), f)) {
      // Fields after the parenthesised command: state is field 3, utime 14 and stime 15.
      const char *p = strrchr(stat, ')');
      long utime = 0, stime = 0;
      if (p && sscanf(p + 2, "%*c %*d %*d %*d %*d %*d %*u %*u %*u %*u %*u %ld %ld", &utime, &stime) == 2)
        ticks += utime + stime;
    }
    fclose(f);
  }
  closedir(dir);
}

}  // namespace

int main() {
  dInitODE2(0);
  dSetMessageHandler(countMessage);
  world = dWorldCreate();
  dWorldSetGravity(world, 0, 0, -9.81);
  dWorldSetERP(world, 0.2);
  dWorldSetCFM(world, 1e-5);
  space = dSimpleSpaceCreate(0);
  contacts = dJointGroupCreate(0);
  dCreatePlane(space, 0, 0, 1, 0);
  for (int r = 0; r < kRobots; ++r)
    createRobot(r);
  // Loose boxes that hit the robots and each other, so that islands form and merge during the run.
  for (int i = 0; i < 8; ++i) {
    dBodyID b = dBodyCreate(world);
    dMass m;
    dMassSetBox(&m, 300.0, 0.05, 0.05, 0.05);
    dBodySetMass(b, &m);
    dBodySetPosition(b, 0.3 * i, 0.05, 1.8 + 0.1 * i);
    dGeomID g = dCreateBox(space, 0.05, 0.05, 0.05);
    dGeomSetBody(g, b);
    bodies.push_back(b);
  }

  for (int step = 0; step < kSteps; ++step) {
    for (size_t j = 0; j < motors.size(); ++j)
      dJointSetHingeParam(motors[j], dParamVel, 2.0 * std::sin(0.01 * step + 0.7 * j));
    dSpaceCollide(space, 0, nearCallback);
    dWorldStep(world, kTimeStep);
    dJointGroupEmpty(contacts);
  }

  uint64_t h = 1469598103934665603ull;
  for (size_t i = 0; i < bodies.size(); ++i) {
    hashBytes(h, dBodyGetPosition(bodies[i]), 3 * sizeof(dReal));
    hashBytes(h, dBodyGetQuaternion(bodies[i]), 4 * sizeof(dReal));
    hashBytes(h, dBodyGetLinearVel(bodies[i]), 3 * sizeof(dReal));
    hashBytes(h, dBodyGetAngularVel(bodies[i]), 3 * sizeof(dReal));
  }
  int workers;
  long ticks;
  islandWorkers(workers, ticks);
  printf("digest %016llx steps %d bodies %zu workers %d worker_cpu_ticks %ld messages %d\n", (unsigned long long)h, kSteps,
         bodies.size(), workers, ticks, messageCount);

  dJointGroupDestroy(contacts);
  dSpaceDestroy(space);
  dWorldDestroy(world);
  dCloseODE();
  return 0;
}
