/*
 * Description:  Test Supervisor device API
 *               This file tests that a physics pause made with wb_supervisor_node_pause_physics holds when bodies are
 *               created or rebuilt while it lasts:
 *                 a. a jointed solid is imported into a paused robot,
 *                 b. the physics field of a paused robot and of its jointed arm are replaced,
 *                 c. the auto-disable time of the world is set to 0.
 *               After each event, the paused robots, which float in the air, must stay exactly where they are for 50 steps.
 *               It also tests that a box paused while it rests on another box that moves stays still, that the velocity
 *               of a paused body is 0, that resuming a solid that is not paused does nothing, and that resumed robots fall.
 */

#include <math.h>
#include <string.h>

#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 16
#define STILL_STEPS 50
#define MAX_TRACKED 8

typedef struct {
  WbNodeRef node;
  const char *name;
  double pose[12];  // position and orientation
} Tracked;

static Tracked tracked[MAX_TRACKED];
static int n_tracked = 0;

static void get_pose(WbNodeRef node, double pose[12]) {
  memcpy(pose, wb_supervisor_node_get_position(node), 3 * sizeof(double));
  memcpy(pose + 3, wb_supervisor_node_get_orientation(node), 9 * sizeof(double));
}

static WbNodeRef track(const char *def) {
  WbNodeRef node = wb_supervisor_node_get_from_def(def);
  ts_assert_pointer_not_null(node, "Cannot get %s.", def);
  tracked[n_tracked].node = node;
  tracked[n_tracked].name = def;
  get_pose(node, tracked[n_tracked].pose);
  ++n_tracked;
  return node;
}

// every tracked solid must be exactly where it was recorded
static void check_still(const char *phase, int step) {
  for (int i = 0; i < n_tracked; ++i) {
    double pose[12];
    get_pose(tracked[i].node, pose);
    for (int j = 0; j < 12; ++j)
      ts_assert_boolean_equal(
        pose[j] == tracked[i].pose[j], "%s: the paused solid %s has moved after %d steps: %s[%d] = %a instead of %a.", phase,
        tracked[i].name, step, j < 3 ? "position" : "orientation", j < 3 ? j : j - 3, pose[j], tracked[i].pose[j]);
  }
}

static void step_and_check_still(const char *phase) {
  for (int i = 1; i <= STILL_STEPS; ++i) {
    wb_robot_step(TIME_STEP);
    check_still(phase, i);
  }
}

static void replace_physics(WbNodeRef node, const char *physics) {
  WbFieldRef field = wb_supervisor_node_get_field(node, "physics");
  wb_supervisor_field_remove_sf(field);
  wb_supervisor_field_import_sf_node_from_string(field, physics);
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbNodeRef import_robot = track("IMPORT_ROBOT");
  WbNodeRef physics_robot = track("PHYSICS_ROBOT");
  WbNodeRef physics_arm = track("PHYSICS_ARM");
  WbNodeRef disable_robot = track("DISABLE_ROBOT");
  track("DISABLE_ARM");
  WbNodeRef moving_ball = wb_supervisor_node_get_from_def("MOVING_BALL");
  WbNodeRef falling_ball = wb_supervisor_node_get_from_def("FALLING_BALL");
  WbNodeRef world_info = wb_supervisor_node_get_from_def("WORLD_INFO");
  ts_assert_pointer_not_null(moving_ball, "Cannot get MOVING_BALL.");
  ts_assert_pointer_not_null(falling_ball, "Cannot get FALLING_BALL.");
  ts_assert_pointer_not_null(world_info, "Cannot get WORLD_INFO.");

  // the robots float in the air: they stay there only while they are paused
  wb_supervisor_node_pause_physics(import_robot);
  wb_supervisor_node_pause_physics(physics_robot);
  wb_supervisor_node_pause_physics(disable_robot);
  for (int i = 0; i < 10; ++i)
    wb_robot_step(TIME_STEP);
  check_still("initial pause", 10);

  // a box paused while it rests on another box, which is still settling: the contacts between the boxes must not move it
  WbNodeRef contact_top = track("CONTACT_TOP");
  wb_supervisor_node_pause_physics(contact_top);

  // the velocity of a body paused while it falls is 0
  wb_supervisor_node_pause_physics(moving_ball);
  wb_robot_step(TIME_STEP);
  check_still("contact", 1);
  const double *velocity = wb_supervisor_node_get_velocity(moving_ball);
  for (int i = 0; i < 6; ++i)
    ts_assert_boolean_equal(velocity[i] == 0.0, "The velocity of the paused ball is not 0: velocity[%d] = %a.", i, velocity[i]);
  track("MOVING_BALL");

  // a. import a jointed solid into a paused robot
  WbFieldRef children = wb_supervisor_node_get_field(import_robot, "children");
  wb_supervisor_field_import_mf_node_from_string(
    children, -1,
    "HingeJoint { jointParameters HingeJointParameters { axis 0 1 0 anchor 0.15 0 0 } endPoint DEF IMPORTED_ARM Solid { "
    "translation 0.3 0 0 children [ DEF IMPORTED_ARM_SHAPE Shape { geometry Box { size 0.3 0.05 0.05 } } ] "
    "boundingObject USE IMPORTED_ARM_SHAPE physics Physics { density -1 mass 0.5 } } }");
  wb_robot_step(TIME_STEP);
  check_still("import", 1);
  track("IMPORTED_ARM");
  step_and_check_still("import");

  // b. replace the physics node of a paused robot and of its jointed arm; resuming the arm alone does not resume it, because
  // its robot is paused
  replace_physics(physics_robot, "Physics { density -1 mass 2 }");
  replace_physics(physics_arm, "Physics { density -1 mass 0.3 }");
  wb_robot_step(TIME_STEP);
  check_still("physics change", 1);
  wb_supervisor_node_resume_physics(physics_arm);
  step_and_check_still("physics change");

  // c. set the auto-disable time of the world to 0, which re-enables the bodies in the physics engine
  wb_supervisor_field_set_sf_float(wb_supervisor_node_get_field(world_info, "physicsDisableTime"), 0.0);
  wb_robot_step(TIME_STEP);
  check_still("physicsDisableTime 0", 1);
  step_and_check_still("physicsDisableTime 0");

  // resuming a solid that is not paused does nothing: the falling ball keeps its velocity
  double vz = wb_supervisor_node_get_velocity(falling_ball)[2];
  ts_assert_boolean_equal(vz < -10.0, "The free ball does not fall: vertical velocity %g m/s.", vz);
  wb_supervisor_node_resume_physics(falling_ball);
  wb_robot_step(TIME_STEP);
  const double vz2 = wb_supervisor_node_get_velocity(falling_ball)[2];
  ts_assert_double_in_delta(vz2, vz - 9.81 * TIME_STEP / 1000.0, 1e-6,
                            "Resuming a ball that is not paused has changed its velocity: %g m/s instead of %g m/s.", vz2,
                            vz - 9.81 * TIME_STEP / 1000.0);

  // resumed robots fall, from rest
  const double z0[3] = {wb_supervisor_node_get_position(import_robot)[2], wb_supervisor_node_get_position(physics_robot)[2],
                        wb_supervisor_node_get_position(disable_robot)[2]};
  wb_supervisor_node_resume_physics(import_robot);
  wb_supervisor_node_resume_physics(physics_robot);
  wb_supervisor_node_resume_physics(disable_robot);
  wb_robot_step(TIME_STEP);
  vz = wb_supervisor_node_get_velocity(import_robot)[2];
  ts_assert_boolean_equal(vz < 0.0 && vz > -0.5, "The resumed robot does not restart at rest: vertical velocity %g m/s.", vz);
  for (int i = 0; i < 20; ++i)
    wb_robot_step(TIME_STEP);
  const WbNodeRef robots[3] = {import_robot, physics_robot, disable_robot};
  for (int i = 0; i < 3; ++i) {
    const double z = wb_supervisor_node_get_position(robots[i])[2];
    ts_assert_boolean_equal(z < z0[i] - 0.1, "Robot %d does not fall after it is resumed: z = %g instead of < %g.", i, z,
                            z0[i] - 0.1);
  }

  ts_send_success();
  return EXIT_SUCCESS;
}
