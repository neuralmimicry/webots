/*************************************************************************
 *                                                                       *
 * Open Dynamics Engine, Copyright (C) 2001,2002 Russell L. Smith.       *
 * All rights reserved.  Email: russ@q12.org   Web: www.q12.org          *
 *                                                                       *
 * This library is free software; you can redistribute it and/or         *
 * modify it under the terms of EITHER:                                  *
 *   (1) The GNU Lesser General Public License as published by the Free  *
 *       Software Foundation; either version 2.1 of the License, or (at  *
 *       your option) any later version. The text of the GNU Lesser      *
 *       General Public License is included with this library in the     *
 *       file LICENSE.TXT.                                               *
 *   (2) The BSD-style license that is included with this library in     *
 *       the file LICENSE-BSD.TXT.                                       *
 *                                                                       *
 * This library is distributed in the hope that it will be useful,       *
 * but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the files    *
 * LICENSE.TXT and LICENSE-BSD.TXT for more details.                     *
 *                                                                       *
 *************************************************************************/

#include <ode/ode.h>
#include "config.h"
#include "objects.h"
#include "joints/joint.h"
#include "util.h"
#include "error.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <new>
#include <thread>
#include <vector>
#ifdef __linux__
#include <pthread.h>
#endif

// Set on a thread that steps islands in parallel: dxStepBody then leaves the geom notifications (dGeomMoved) to
// the caller, which issues them afterwards in the serial order. They reorder the geoms in their spaces, which
// decides the order of the next collision pass and so of its contact joints.
static thread_local bool defer_geom_notifications = false;

#define dMIN(A,B)  ((A)>(B) ? (B) : (A))
#define dMAX(A,B)  ((B)>(A) ? (B) : (A))

//****************************************************************************
// Malloc based world stepping memory manager

dxWorldProcessMemoryManager g_WorldProcessMallocMemoryManager(dAlloc, dRealloc, dFree);
dxWorldProcessMemoryReserveInfo g_WorldProcessDefaultReserveInfo(dWORLDSTEP_RESERVEFACTOR_DEFAULT, dWORLDSTEP_RESERVESIZE_DEFAULT);

//****************************************************************************
// dxWorldProcessContext

dxWorldProcessContext::dxWorldProcessContext():
  m_pmaIslandsArena(NULL),
  m_pmaStepperArena(NULL)
{
    // Do nothing
}

dxWorldProcessContext::~dxWorldProcessContext()
{
  if (m_pmaIslandsArena)
  {
    dxWorldProcessMemArena::FreeMemArena(m_pmaIslandsArena);
  }

  if (m_pmaStepperArena)
  {
    dxWorldProcessMemArena::FreeMemArena(m_pmaStepperArena);
  }
}

bool dxWorldProcessContext::IsStructureValid() const
{
  return (!m_pmaIslandsArena || m_pmaIslandsArena->IsStructureValid()) && (!m_pmaStepperArena || m_pmaStepperArena->IsStructureValid());
}

void dxWorldProcessContext::CleanupContext()
{
  if (m_pmaIslandsArena)
  {
    m_pmaIslandsArena->ResetState();
  }

  if (m_pmaStepperArena)
  {
    m_pmaStepperArena->ResetState();
  }
}

dxWorldProcessMemArena *dxWorldProcessContext::ReallocateIslandsMemArena(size_t nMemoryRequirement,
    const dxWorldProcessMemoryManager *pmmMemortManager, float fReserveFactor, unsigned uiReserveMinimum)
{
    dxWorldProcessMemArena *pmaExistingArena = GetIslandsMemArena();
    dxWorldProcessMemArena *pmaNewMemArena = dxWorldProcessMemArena::ReallocateMemArena(pmaExistingArena, nMemoryRequirement, pmmMemortManager, fReserveFactor, uiReserveMinimum);
    SetIslandsMemArena(pmaNewMemArena);
    return pmaNewMemArena;
}

dxWorldProcessMemArena *dxWorldProcessContext::ReallocateStepperMemArena(size_t nMemoryRequirement,
  const dxWorldProcessMemoryManager *pmmMemortManager, float fReserveFactor, unsigned uiReserveMinimum)
{
    dxWorldProcessMemArena *pmaExistingArena = GetStepperMemArena();
    dxWorldProcessMemArena *pmaNewMemArena = dxWorldProcessMemArena::ReallocateMemArena(pmaExistingArena, nMemoryRequirement, pmmMemortManager, fReserveFactor, uiReserveMinimum);
    SetStepperMemArena(pmaNewMemArena);
    return pmaNewMemArena;
}

//****************************************************************************
// Auto disabling

void dInternalHandleAutoDisabling (dxWorld *world, dReal stepSize)
{
    dxBody *bb;
    for ( bb=world->firstbody; bb; bb=(dxBody*)bb->next )
    {
        // don't freeze objects mid-air (patch 1586738)
        if ( bb->firstjoint == NULL ) continue;

        // nothing to do unless this body is currently enabled and has
        // the auto-disable flag set
        if ( (bb->flags & (dxBodyAutoDisable|dxBodyDisabled)) != dxBodyAutoDisable ) continue;

        // if sampling / threshold testing is disabled, we can never sleep.
        if ( bb->adis.average_samples == 0 ) continue;

        //
        // see if the body is idle
        //

#ifndef dNODEBUG
        // sanity check
        if ( bb->average_counter >= bb->adis.average_samples )
        {
            dUASSERT( bb->average_counter < bb->adis.average_samples, "buffer overflow" );

            // something is going wrong, reset the average-calculations
            bb->average_ready = 0; // not ready for average calculation
            bb->average_counter = 0; // reset the buffer index
        }
#endif // dNODEBUG

        // sample the linear and angular velocity
        bb->average_lvel_buffer[bb->average_counter][0] = bb->lvel[0];
        bb->average_lvel_buffer[bb->average_counter][1] = bb->lvel[1];
        bb->average_lvel_buffer[bb->average_counter][2] = bb->lvel[2];
        bb->average_avel_buffer[bb->average_counter][0] = bb->avel[0];
        bb->average_avel_buffer[bb->average_counter][1] = bb->avel[1];
        bb->average_avel_buffer[bb->average_counter][2] = bb->avel[2];
        bb->average_counter++;

        // buffer ready test
        if ( bb->average_counter >= bb->adis.average_samples )
        {
            bb->average_counter = 0; // fill the buffer from the beginning
            bb->average_ready = 1; // this body is ready now for average calculation
        }

        int idle = 0; // Assume it's in motion unless we have samples to disprove it.

        // enough samples?
        if ( bb->average_ready )
        {
            idle = 1; // Initial assumption: IDLE

            // the sample buffers are filled and ready for calculation
            dVector3 average_lvel, average_avel;

            // Store first velocity samples
            average_lvel[0] = bb->average_lvel_buffer[0][0];
            average_avel[0] = bb->average_avel_buffer[0][0];
            average_lvel[1] = bb->average_lvel_buffer[0][1];
            average_avel[1] = bb->average_avel_buffer[0][1];
            average_lvel[2] = bb->average_lvel_buffer[0][2];
            average_avel[2] = bb->average_avel_buffer[0][2];

            // If we're not in "instantaneous mode"
            if ( bb->adis.average_samples > 1 )
            {
                // add remaining velocities together
                for ( unsigned int i = 1; i < bb->adis.average_samples; ++i )
                {
                    average_lvel[0] += bb->average_lvel_buffer[i][0];
                    average_avel[0] += bb->average_avel_buffer[i][0];
                    average_lvel[1] += bb->average_lvel_buffer[i][1];
                    average_avel[1] += bb->average_avel_buffer[i][1];
                    average_lvel[2] += bb->average_lvel_buffer[i][2];
                    average_avel[2] += bb->average_avel_buffer[i][2];
                }

                // make average
                dReal r1 = dReal( 1.0 ) / dReal( bb->adis.average_samples );

                average_lvel[0] *= r1;
                average_avel[0] *= r1;
                average_lvel[1] *= r1;
                average_avel[1] *= r1;
                average_lvel[2] *= r1;
                average_avel[2] *= r1;
            }

            // threshold test
            dReal av_lspeed, av_aspeed;
            av_lspeed = dCalcVectorDot3( average_lvel, average_lvel );
            if ( av_lspeed > bb->adis.linear_average_threshold )
            {
                idle = 0; // average linear velocity is too high for idle
            }
            else
            {
                av_aspeed = dCalcVectorDot3( average_avel, average_avel );
                if ( av_aspeed > bb->adis.angular_average_threshold )
                {
                    idle = 0; // average angular velocity is too high for idle
                }
            }
        }

        // if it's idle, accumulate steps and time.
        // these counters won't overflow because this code doesn't run for disabled bodies.
        if (idle) {
            bb->adis_stepsleft--;
            bb->adis_timeleft -= stepSize;
        }
        else {
            // Reset countdowns
            bb->adis_stepsleft = bb->adis.idle_steps;
            bb->adis_timeleft = bb->adis.idle_time;
        }

        // disable the body if it's idle for a long enough time
        if ( bb->adis_stepsleft <= 0 && bb->adis_timeleft <= 0 )
        {
            bb->flags |= dxBodyDisabled; // set the disable flag

            // disabling bodies should also include resetting the velocity
            // should prevent jittering in big "islands"
            bb->lvel[0] = 0;
            bb->lvel[1] = 0;
            bb->lvel[2] = 0;
            bb->avel[0] = 0;
            bb->avel[1] = 0;
            bb->avel[2] = 0;
        }
    }
}

//****************************************************************************
// body rotation

// return sin(x)/x. this has a singularity at 0 so special handling is needed
// for small arguments.

static inline dReal sinc (dReal x)
{
    // if |x| < 1e-4 then use a taylor series expansion. this two term expansion
    // is actually accurate to one LS bit within this range if double precision
    // is being used - so don't worry!
    if (dFabs(x) < 1.0e-4) return REAL(1.0) - x*x*REAL(0.166666666666666666667);
    else return dSin(x)/x;
}

// given a body b, apply its linear and angular rotation over the time
// interval h, thereby adjusting its position and orientation.

void dxStepBody (dxBody *b, dReal h)
{
    // cap the angular velocity
    if (b->flags & dxBodyMaxAngularSpeed) {
        const dReal max_ang_speed = b->max_angular_speed;
        const dReal aspeed = dCalcVectorDot3( b->avel, b->avel );
        if (aspeed > max_ang_speed*max_ang_speed) {
            const dReal coef = max_ang_speed/dSqrt(aspeed);
            dScaleVector3(b->avel, coef);
        }
    }
    // end of angular velocity cap

    // handle linear velocity
    for (unsigned int j=0; j<3; j++) b->posr.pos[j] += h * b->lvel[j];

    if (b->flags & dxBodyFlagFiniteRotation) {
        dVector3 irv;	// infitesimal rotation vector
        dQuaternion q;	// quaternion for finite rotation

        if (b->flags & dxBodyFlagFiniteRotationAxis) {
            // split the angular velocity vector into a component along the finite
            // rotation axis, and a component orthogonal to it.
            dVector3 frv;		// finite rotation vector
            dReal k = dCalcVectorDot3 (b->finite_rot_axis,b->avel);
            frv[0] = b->finite_rot_axis[0] * k;
            frv[1] = b->finite_rot_axis[1] * k;
            frv[2] = b->finite_rot_axis[2] * k;
            irv[0] = b->avel[0] - frv[0];
            irv[1] = b->avel[1] - frv[1];
            irv[2] = b->avel[2] - frv[2];

            // make a rotation quaternion q that corresponds to frv * h.
            // compare this with the full-finite-rotation case below.
            h *= REAL(0.5);
            dReal theta = k * h;
            q[0] = dCos(theta);
            dReal s = sinc(theta) * h;
            q[1] = frv[0] * s;
            q[2] = frv[1] * s;
            q[3] = frv[2] * s;
        }
        else {
            // make a rotation quaternion q that corresponds to w * h
            dReal wlen = dSqrt (b->avel[0]*b->avel[0] + b->avel[1]*b->avel[1] +
                b->avel[2]*b->avel[2]);
            h *= REAL(0.5);
            dReal theta = wlen * h;
            q[0] = dCos(theta);
            dReal s = sinc(theta) * h;
            q[1] = b->avel[0] * s;
            q[2] = b->avel[1] * s;
            q[3] = b->avel[2] * s;
        }

        // do the finite rotation
        dQuaternion q2;
        dQMultiply0 (q2,q,b->q);
        for (unsigned int j=0; j<4; j++) b->q[j] = q2[j];

        // do the infitesimal rotation if required
        if (b->flags & dxBodyFlagFiniteRotationAxis) {
            dReal dq[4];
            dWtoDQ (irv,b->q,dq);
            for (unsigned int j=0; j<4; j++) b->q[j] += h * dq[j];
        }
    }
    else {
        // the normal way - do an infitesimal rotation
        dReal dq[4];
        dWtoDQ (b->avel,b->q,dq);
        for (unsigned int j=0; j<4; j++) b->q[j] += h * dq[j];
    }

    // normalize the quaternion and convert it to a rotation matrix
    dNormalize4 (b->q);
    dQtoR (b->q,b->posr.R);

    if (!defer_geom_notifications) {
        // notify all attached geoms that this body has moved
        for (dxGeom *geom = b->geom; geom; geom = dGeomGetBodyNext (geom))
            dGeomMoved (geom);

        // notify the user
        if (b->moved_callback != NULL) {
            b->moved_callback(b);
        }
    }

    // damping
    if (b->flags & dxBodyLinearDamping) {
        const dReal lin_threshold = b->dampingp.linear_threshold;
        const dReal lin_speed = dCalcVectorDot3( b->lvel, b->lvel );
        if ( lin_speed > lin_threshold) {
            const dReal k = 1 - b->dampingp.linear_scale;
            dScaleVector3(b->lvel, k);
        }
    }
    if (b->flags & dxBodyAngularDamping) {
        const dReal ang_threshold = b->dampingp.angular_threshold;
        const dReal ang_speed = dCalcVectorDot3( b->avel, b->avel );
        if ( ang_speed > ang_threshold) {
            const dReal k = 1 - b->dampingp.angular_scale;
            dScaleVector3(b->avel, k);
        }
    }
}

//****************************************************************************
// island processing

// This estimates dynamic memory requirements for dxProcessIslands
static size_t EstimateIslandsProcessingMemoryRequirements(dxWorld *world)
{
    size_t res = 0;

    size_t islandcounts = dEFFICIENT_SIZE((size_t)(unsigned)world->nb * 2 * sizeof(int));
    res += islandcounts;

    size_t bodiessize = dEFFICIENT_SIZE((size_t)(unsigned)world->nb * sizeof(dxBody*));
    size_t jointssize = dEFFICIENT_SIZE((size_t)(unsigned)world->nj * sizeof(dxJoint*));
    res += bodiessize + jointssize;

    size_t sesize = (bodiessize < jointssize) ? bodiessize : jointssize;
    res += sesize;

    return res;
}

static size_t BuildIslandsAndEstimateStepperMemoryRequirements(
    dxWorldProcessIslandsInfo &islandsInfo, dxWorldProcessMemArena *memarena,
    dxWorld *world, dReal stepSize, dmemestimate_fn_t stepperEstimate)
{
  const unsigned int sizeelements = 2;
    size_t maxreq = 0;

    // handle auto-disabling of bodies
    dInternalHandleAutoDisabling (world,stepSize);

    unsigned int nb = world->nb, nj = world->nj;
    // Make array for island body/joint counts
    unsigned int *islandsizes = memarena->AllocateArray<unsigned int>(2 * (size_t)nb);
    unsigned int *sizescurr;

    // make arrays for body and joint lists (for a single island) to go into
    dxBody **body = memarena->AllocateArray<dxBody *>(nb);
    dxJoint **joint = memarena->AllocateArray<dxJoint *>(nj);

    BEGIN_STATE_SAVE(memarena, stackstate) {
        // allocate a stack of unvisited bodies in the island. the maximum size of
        // the stack can be the lesser of the number of bodies or joints, because
        // new bodies are only ever added to the stack by going through untagged
        // joints. all the bodies in the stack must be tagged!
        unsigned int stackalloc = (nj < nb) ? nj : nb;
        dxBody **stack = memarena->AllocateArray<dxBody *>(stackalloc);

        {
            // set all body/joint tags to 0
            for (dxBody *b=world->firstbody; b; b=(dxBody*)b->next) b->tag = 0;
            for (dxJoint *j=world->firstjoint; j; j=(dxJoint*)j->next) j->tag = 0;
        }

        sizescurr = islandsizes;
        dxBody **bodystart = body;
        dxJoint **jointstart = joint;
        for (dxBody *bb=world->firstbody; bb; bb=(dxBody*)bb->next) {
            // get bb = the next enabled, untagged body, and tag it
            if (!bb->tag) {
                if (!(bb->flags & dxBodyDisabled)) {
                    bb->tag = 1;

                    dxBody **bodycurr = bodystart;
                    dxJoint **jointcurr = jointstart;

                    // tag all bodies and joints starting from bb.
                    *bodycurr++ = bb;

                    unsigned int stacksize = 0;
                    dxBody *b = bb;

                    while (true) {
                        // traverse and tag all body's joints, add untagged connected bodies
                        // to stack
                        for (dxJointNode *n=b->firstjoint; n; n=n->next) {
                            dxJoint *njoint = n->joint;
                            if (!njoint->tag) {
                                if (njoint->isEnabled()) {
                                    njoint->tag = 1;
                                    *jointcurr++ = njoint;

                                    dxBody *nbody = n->body;
                                    // Body disabled flag is not checked here. This is how auto-enable works.
                                    if (nbody && nbody->tag <= 0) {
                                        nbody->tag = 1;
                                        // Make sure all bodies are in the enabled state.
                                        nbody->flags &= ~dxBodyDisabled;
                                        stack[stacksize++] = nbody;
                                    }
                                } else {
                                    njoint->tag = -1; // Used in Step to prevent search over disabled joints (not needed for QuickStep so far)
                                }
                            }
                        }
                        dIASSERT(stacksize <= (unsigned int)world->nb);
                        dIASSERT(stacksize <= (unsigned int)world->nj);

                        if (stacksize == 0) {
                            break;
                        }

                        b = stack[--stacksize];	// pop body off stack
                        *bodycurr++ = b;	// put body on body list
                    }

                    unsigned int bcount = (unsigned int)(bodycurr - bodystart);
                    unsigned int jcount = (unsigned int)(jointcurr - jointstart);
                    dIASSERT((size_t)(bodycurr - bodystart) <= (size_t)UINT_MAX);
                    dIASSERT((size_t)(jointcurr - jointstart) <= (size_t)UINT_MAX);

          sizescurr[0] = bcount;
          sizescurr[1] = jcount;
          sizescurr += sizeelements;

                    size_t islandreq = stepperEstimate(bodystart, bcount, jointstart, jcount);
                    maxreq = (maxreq > islandreq) ? maxreq : islandreq;

                    bodystart = bodycurr;
                    jointstart = jointcurr;
                } else {
                    bb->tag = -1; // Not used so far (assigned to retain consistency with joints)
                }
            }
        }
    } END_STATE_SAVE(memarena, stackstate);

# ifndef dNODEBUG
    // if debugging, check that all objects (except for disabled bodies,
    // unconnected joints, and joints that are connected to disabled bodies)
    // were tagged.
    {
        for (dxBody *b=world->firstbody; b; b=(dxBody*)b->next) {
            if (b->flags & dxBodyDisabled) {
                if (b->tag > 0) dDebug (0,"disabled body tagged");
            }
            else {
                if (b->tag <= 0) dDebug (0,"enabled body not tagged");
            }
        }
        for (dxJoint *j=world->firstjoint; j; j=(dxJoint*)j->next) {
            if ( (( j->node[0].body && (j->node[0].body->flags & dxBodyDisabled)==0 ) ||
                (j->node[1].body && (j->node[1].body->flags & dxBodyDisabled)==0) )
                &&
                j->isEnabled() ) {
                    if (j->tag <= 0) dDebug (0,"attached enabled joint not tagged");
            }
            else {
                if (j->tag > 0) dDebug (0,"unattached or disabled joint tagged");
            }
        }
    }
# endif

    size_t islandcount = ((size_t)(sizescurr - islandsizes) / sizeelements);
    islandsInfo.AssignInfo(islandcount, islandsizes, body, joint);

    return maxreq;
}

// this groups all joints and bodies in a world into islands. all objects
// in an island are reachable by going through connected bodies and joints.
// each island can be simulated separately.
// note that joints that are not attached to anything will not be included
// in any island, an so they do not affect the simulation.
//
// this function starts new island from unvisited bodies. however, it will
// never start a new islands from a disabled body. thus islands of disabled
// bodies will not be included in the simulation. disabled bodies are
// re-enabled if they are found to be part of an active island.

//****************************************************************************
// Island-parallel stepping
//
// WEBOTS_ODE_ISLAND_THREADS=N (default 1) steps the islands of dWorldStep on up to N threads: the calling thread
// and N-1 persistent workers. Every island is stepped by the same code, in its own stepper arena laid out exactly
// as the serial arena, and touches only its own bodies and joints, so each island's result is bit-identical to the
// serial one. What islands share is put back in the serial order on the calling thread once all are stepped: the
// geom notifications of dxStepBody, and the messages raised while stepping. Worlds with a body moved callback, and
// steps with fewer than two islands worth a thread, stay serial.

namespace {

// Islands with fewer joints than this are cheaper to step than to hand to another thread.
const unsigned int kMinIslandJointsForThread = 8;

unsigned int IslandThreadsFromEnvironment()
{
    const char *value = getenv("WEBOTS_ODE_ISLAND_THREADS");
    if (value == NULL || *value == '\0') return 1;
    char *end = NULL;
    long threads = strtol(value, &end, 10);
    if (end == value || *end != '\0' || threads < 1) {
        dMessage(0, "WEBOTS_ODE_ISLAND_THREADS=\"%s\" is not a positive integer: islands are stepped serially", value);
        return 1;
    }
    return threads > 64 ? 64 : (unsigned int)threads;
}

struct IslandJob
{
    dxWorld *world;
    dReal stepSize;
    dstepper_fn_t stepper;
    dxBody *const *body;
    dxJoint *const *joint;
    const unsigned int *sizes;              // body count, joint count per island
    const size_t *bodyOffset;               // first body of each island in body
    const size_t *jointOffset;              // first joint of each island in joint
    const size_t *order;                    // islands, most joints first
    dxCapturedMessages *const *messages;    // per island
    size_t count;
    std::atomic<size_t> next;
};

class IslandThreadPool
{
public:
    // NULL when islands are stepped serially.
    static IslandThreadPool *Instance()
    {
        // Never destroyed: workers stay blocked on the pool until the process exits.
        static IslandThreadPool *const pool = Create();
        return pool;
    }

    unsigned int Participants() const { return m_workerCount + 1; }

    // One world at a time: a step that finds the pool busy (ode_MT steps cluster worlds on several threads) runs
    // serially.
    bool TryAcquire() { return m_busy.try_lock(); }
    void Release() { m_busy.unlock(); }

    // Per-island scratch, kept between steps. Only valid while the pool is acquired.
    std::vector<size_t> bodyOffset, jointOffset, order;
    std::vector<dxCapturedMessages *> messages;

    // Steps every island of job: workers use their own arenas (grown to arenaSize), the caller callerArena.
    // Returns false, having stepped nothing, if a worker arena cannot be allocated.
    bool Run(IslandJob &job, dxWorldProcessMemArena *callerArena, size_t arenaSize)
    {
        for (unsigned int i = 0; i < m_workerCount; ++i) {
            dxWorldProcessMemArena *arena = m_arenas[i];
            if (arena == NULL || arena->GetMemorySize() < arenaSize) {
                arena = dxWorldProcessMemArena::ReallocateMemArena(arena, arenaSize, &g_WorldProcessMallocMemoryManager,
                                                                   1.0f, 0);
                m_arenas[i] = arena;
                if (arena == NULL) return false;
            }
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_job = &job;
            m_remaining = m_workerCount;
            ++m_generation;
        }
        m_wake.notify_all();
        Work(job, callerArena);
        std::unique_lock<std::mutex> lock(m_mutex);
        m_done.wait(lock, [this] { return m_remaining == 0; });
        m_job = NULL;
        return true;
    }

private:
    explicit IslandThreadPool(unsigned int workerCount):
        m_workerCount(workerCount), m_arenas(workerCount, (dxWorldProcessMemArena *)NULL), m_job(NULL),
        m_generation(0), m_remaining(0)
    {
        for (unsigned int i = 0; i < workerCount; ++i)
            std::thread(&IslandThreadPool::WorkerLoop, this, i).detach();
    }

    static IslandThreadPool *Create()
    {
        unsigned int threads = IslandThreadsFromEnvironment();
        return threads > 1 ? new IslandThreadPool(threads - 1) : NULL;
    }

    static void Work(IslandJob &job, dxWorldProcessMemArena *arena)
    {
        defer_geom_notifications = true;
        for (;;) {
            size_t n = job.next.fetch_add(1, std::memory_order_relaxed);
            if (n >= job.count) break;
            size_t island = job.order[n];
            dxCaptureThreadMessages(job.messages[island]);
            BEGIN_STATE_SAVE(arena, stepperstate) {
                job.stepper(arena, job.world, job.body + job.bodyOffset[island], job.sizes[2 * island],
                            job.joint + job.jointOffset[island], job.sizes[2 * island + 1], job.stepSize);
            } END_STATE_SAVE(arena, stepperstate);
            dxCaptureThreadMessages(NULL);
        }
        defer_geom_notifications = false;
    }

    void WorkerLoop(unsigned int index)
    {
#ifdef __linux__
        char name[16];
        snprintf(name, sizeof(name), "ode-island-%u", index + 1);
        pthread_setname_np(pthread_self(), name);
#endif
        unsigned long seen = 0;
        for (;;) {
            IslandJob *job;
            dxWorldProcessMemArena *arena;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_wake.wait(lock, [this, seen] { return m_generation != seen; });
                seen = m_generation;
                job = m_job;
                arena = m_arenas[index];
            }
            Work(*job, arena);
            std::lock_guard<std::mutex> lock(m_mutex);
            if (--m_remaining == 0) m_done.notify_one();
        }
    }

    const unsigned int m_workerCount;
    std::vector<dxWorldProcessMemArena *> m_arenas;
    std::mutex m_busy;
    std::mutex m_mutex;
    std::condition_variable m_wake, m_done;
    IslandJob *m_job;
    unsigned long m_generation;
    unsigned int m_remaining;
};

// Steps the islands on the island thread pool. Returns false, having stepped nothing, when they should be
// stepped serially instead.
bool ProcessIslandsInParallel(dxWorld *world, const dxWorldProcessIslandsInfo &islandsInfo, dReal stepSize,
                              dstepper_fn_t stepper, dxWorldProcessMemArena *stepperarena)
{
    const size_t islandcount = islandsInfo.GetIslandsCount();
    if (islandcount < 2) return false;
    IslandThreadPool *pool = IslandThreadPool::Instance();
    if (pool == NULL) return false;

    const unsigned int *sizes = islandsInfo.GetIslandSizes();
    unsigned int heavy = 0;
    for (size_t i = 0; i < islandcount && heavy < 2; ++i)
        if (sizes[2 * i + 1] >= kMinIslandJointsForThread) ++heavy;
    if (heavy < 2) return false;

    if (!pool->TryAcquire()) return false;

    dxBody *const *body = islandsInfo.GetBodiesArray();
    dxJoint *const *joint = islandsInfo.GetJointsArray();
    std::vector<size_t> &bodyOffset = pool->bodyOffset, &jointOffset = pool->jointOffset, &order = pool->order;
    bodyOffset.resize(islandcount);
    jointOffset.resize(islandcount);
    order.resize(islandcount);
    size_t bodytotal = 0, jointtotal = 0;
    for (size_t i = 0; i < islandcount; ++i) {
        bodyOffset[i] = bodytotal;
        jointOffset[i] = jointtotal;
        order[i] = i;
        bodytotal += sizes[2 * i];
        jointtotal += sizes[2 * i + 1];
    }

    // A moved callback would run after the body's damping instead of before it: keep such worlds serial.
    for (size_t i = 0; i < bodytotal; ++i) {
        if (body[i]->moved_callback != NULL) {
            pool->Release();
            return false;
        }
    }

    // Biggest islands first, so that the last island to finish is a small one. The order only balances the
    // threads: each island's result does not depend on it.
    std::stable_sort(order.begin(), order.end(), [sizes](size_t a, size_t b) {
        return sizes[2 * a + 1] > sizes[2 * b + 1];
    });

    std::vector<dxCapturedMessages *> &messages = pool->messages;
    while (messages.size() < islandcount) messages.push_back(dxCreateCapturedMessages());
    for (size_t i = 0; i < islandcount; ++i) dxClearCapturedMessages(messages[i]);

    IslandJob job;
    job.world = world;
    job.stepSize = stepSize;
    job.stepper = stepper;
    job.body = body;
    job.joint = joint;
    job.sizes = sizes;
    job.bodyOffset = &bodyOffset[0];
    job.jointOffset = &jointOffset[0];
    job.order = &order[0];
    job.messages = &messages[0];
    job.count = islandcount;
    job.next.store(0, std::memory_order_relaxed);

    if (!pool->Run(job, stepperarena, stepperarena->GetMemorySize())) {
        pool->Release();
        return false;
    }

    // What the serial loop does between and within islands, in its order: each island's messages, and every
    // stepped body's geom notifications (the bodies are stored island after island).
    for (size_t i = 0; i < islandcount; ++i) dxReplayCapturedMessages(messages[i]);
    for (size_t i = 0; i < bodytotal; ++i)
        for (dxGeom *geom = body[i]->geom; geom; geom = dGeomGetBodyNext(geom))
            dGeomMoved(geom);

    pool->Release();
    return true;
}

} // namespace

void dxProcessIslands (dxWorld *world, const dxWorldProcessIslandsInfo &islandsInfo,
  dReal stepSize, dstepper_fn_t stepper, bool islandsindependent)
{
  const unsigned int sizeelements = 2;

  dxStepWorkingMemory *wmem = world->wmem;
  dIASSERT(wmem != NULL);

  dxWorldProcessContext *context = wmem->GetWorldProcessingContext();
  dIASSERT(context != NULL);

  size_t islandcount = islandsInfo.GetIslandsCount();
  unsigned int const *islandsizes = islandsInfo.GetIslandSizes();
  dxBody *const *body = islandsInfo.GetBodiesArray();
  dxJoint *const *joint = islandsInfo.GetJointsArray();

  dxWorldProcessMemArena *stepperarena = context->GetStepperMemArena();

  if (islandsindependent && ProcessIslandsInParallel(world, islandsInfo, stepSize, stepper, stepperarena))
    return;

  dxBody *const *bodystart = body;
  dxJoint *const *jointstart = joint;

  unsigned int const *const sizesend = islandsizes + islandcount * sizeelements;
  for (unsigned int const *sizescurr = islandsizes; sizescurr != sizesend; sizescurr += sizeelements) {
    unsigned int bcount = sizescurr[0];
    unsigned int jcount = sizescurr[1];

    BEGIN_STATE_SAVE(stepperarena, stepperstate) {
      // now do something with body and joint lists
      stepper (stepperarena,world,bodystart,bcount,jointstart,jcount,stepSize);
    } END_STATE_SAVE(stepperarena, stepperstate);

    bodystart += bcount;
    jointstart += jcount;
  }
}

//****************************************************************************
// World processing context management

dxWorldProcessMemArena *dxWorldProcessMemArena::ReallocateMemArena (
    dxWorldProcessMemArena *oldarena, size_t memreq,
    const dxWorldProcessMemoryManager *memmgr, float rsrvfactor, unsigned rsrvminimum)
{
    dxWorldProcessMemArena *arena = oldarena;
    bool allocsuccess = false;

    size_t nOldArenaSize;
    void *pOldArenaBuffer;

    do {
        size_t oldmemsize = oldarena ? oldarena->GetMemorySize() : 0;
        if (oldarena == NULL || oldmemsize < memreq) {
            nOldArenaSize = oldarena ? dxWorldProcessMemArena::MakeArenaSize(oldmemsize) : 0;
            pOldArenaBuffer = oldarena ? oldarena->m_pArenaBegin : NULL;

            if (!dxWorldProcessMemArena::IsArenaPossible(memreq)) {
                break;
            }

            size_t arenareq = dxWorldProcessMemArena::MakeArenaSize(memreq);
            size_t arenareq_with_reserve = AdjustArenaSizeForReserveRequirements(arenareq, rsrvfactor, rsrvminimum);
            size_t memreq_with_reserve = memreq + (arenareq_with_reserve - arenareq);

            if (oldarena != NULL) {
                oldarena->m_pArenaMemMgr->m_fnFree(pOldArenaBuffer, nOldArenaSize);
                oldarena = NULL;

                // Zero variables to avoid another freeing on exit
                pOldArenaBuffer = NULL;
                nOldArenaSize = 0;
            }

            // Allocate new arena
            void *pNewArenaBuffer = memmgr->m_fnAlloc(arenareq_with_reserve);
            if (pNewArenaBuffer == NULL) {
                break;
            }

            arena = (dxWorldProcessMemArena *)dEFFICIENT_PTR(pNewArenaBuffer);

            void *blockbegin = dEFFICIENT_PTR(arena + 1);
            void *blockend = dOFFSET_EFFICIENTLY(blockbegin, memreq_with_reserve);

             arena->m_pAllocBegin = blockbegin;
             arena->m_pAllocEnd = blockend;
             arena->m_pArenaBegin = pNewArenaBuffer;
             arena->m_pAllocCurrent = blockbegin;
             arena->m_pArenaMemMgr = memmgr;
        }

        allocsuccess = true;
    } while (false);

    if (!allocsuccess) {
        if (pOldArenaBuffer != NULL) {
            dIASSERT(oldarena != NULL);
            oldarena->m_pArenaMemMgr->m_fnFree(pOldArenaBuffer, nOldArenaSize);
        }
        arena = NULL;
    }

    return arena;
}

void dxWorldProcessMemArena::FreeMemArena (dxWorldProcessMemArena *arena)
{
    size_t memsize = arena->GetMemorySize();
    size_t arenasize = dxWorldProcessMemArena::MakeArenaSize(memsize);

    void *pArenaBegin = arena->m_pArenaBegin;
    arena->m_pArenaMemMgr->m_fnFree(pArenaBegin, arenasize);
}

size_t dxWorldProcessMemArena::AdjustArenaSizeForReserveRequirements(size_t arenareq, float rsrvfactor, unsigned rsrvminimum)
{
    float scaledarena = arenareq * rsrvfactor;
    size_t adjustedarena = (scaledarena < SIZE_MAX) ? (size_t)scaledarena : SIZE_MAX;
    size_t boundedarena = (adjustedarena > rsrvminimum) ? adjustedarena : (size_t)rsrvminimum;
    return dEFFICIENT_SIZE(boundedarena);
}

bool dxReallocateWorldProcessContext (dxWorld *world, dxWorldProcessIslandsInfo &islandsInfo,
    dReal stepSize, dmemestimate_fn_t stepperEstimate)
{
  dxStepWorkingMemory *wmem = AllocateOnDemand(world->wmem);
  if (wmem == NULL) return false;

  dxWorldProcessContext *context = wmem->SureGetWorldProcessingContext();
  if (context == NULL) return false;
  dIASSERT (context->IsStructureValid());

  const dxWorldProcessMemoryReserveInfo *reserveinfo = wmem->SureGetMemoryReserveInfo();
  const dxWorldProcessMemoryManager *memmgr = wmem->SureGetMemoryManager();

  size_t islandsreq = EstimateIslandsProcessingMemoryRequirements(world);
  dIASSERT(islandsreq == dEFFICIENT_SIZE(islandsreq));

  dxWorldProcessMemArena *stepperarena = NULL;
  dxWorldProcessMemArena *islandsarena = context->ReallocateIslandsMemArena(islandsreq, memmgr, 1.0f, reserveinfo->m_uiReserveMinimum);

  if (islandsarena != NULL)
  {
    size_t stepperreq = BuildIslandsAndEstimateStepperMemoryRequirements(islandsInfo, islandsarena, world, stepSize, stepperEstimate);
    dIASSERT(stepperreq == dEFFICIENT_SIZE(stepperreq));

    stepperarena = context->ReallocateStepperMemArena(stepperreq, memmgr, reserveinfo->m_fReserveFactor, reserveinfo->m_uiReserveMinimum);
  }

  return stepperarena != NULL;
}

void dxCleanupWorldProcessContext (dxWorld *world)
{
  dxStepWorkingMemory *wmem = world->wmem;
  if (wmem != NULL)
  {
    dxWorldProcessContext *context = wmem->GetWorldProcessingContext();
    if (context != NULL)
    {
      context->CleanupContext();
      dIASSERT(context->IsStructureValid());
    }
  }
}

dxWorldProcessMemArena *dxAllocateTemporaryWorldProcessMemArena(
    size_t memreq, const dxWorldProcessMemoryManager *memmgr/*=NULL*/, const dxWorldProcessMemoryReserveInfo *reserveinfo/*=NULL*/)
{
    const dxWorldProcessMemoryManager *surememmgr = memmgr ? memmgr : &g_WorldProcessMallocMemoryManager;
    const dxWorldProcessMemoryReserveInfo *surereserveinfo = reserveinfo ? reserveinfo : &g_WorldProcessDefaultReserveInfo;
    dxWorldProcessMemArena *arena = dxWorldProcessMemArena::ReallocateMemArena(NULL, memreq, surememmgr, surereserveinfo->m_fReserveFactor, surereserveinfo->m_uiReserveMinimum);
    return arena;
}

void dxFreeTemporaryWorldProcessMemArena(dxWorldProcessMemArena *arena)
{
    dxWorldProcessMemArena::FreeMemArena(arena);
}
