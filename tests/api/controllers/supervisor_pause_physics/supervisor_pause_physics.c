/*
 * Description:  Test Supervisor device API
 *               This file contains tests of the physics pause methods:
 *                 wb_supervisor_node_pause_physics,
 *                 wb_supervisor_node_resume_physics
 */

#include <math.h>
#include <string.h>

#include <webots/robot.h>
#include <webots/supervisor.h>

#include "../../../lib/ts_assertion.h"
#include "../../../lib/ts_utils.h"

#define TIME_STEP 16

static int step_count = 0;

static void step(int n) {
  for (int i = 0; i < n; ++i) {
    wb_robot_step(TIME_STEP);
    ++step_count;
  }
}

static void step_to(int n) {
  step(n - step_count);
}

int main(int argc, char **argv) {
  ts_setup(argv[0]);

  WbNodeRef box = wb_supervisor_node_get_from_def("PAUSED_BOX");
  WbNodeRef free_ball = wb_supervisor_node_get_from_def("FREE_BALL");
  WbNodeRef top_ball = wb_supervisor_node_get_from_def("TOP_BALL");
  WbNodeRef spinner = wb_supervisor_node_get_from_def("SPINNER");
  WbNodeRef wheel = wb_supervisor_node_get_from_def("WHEEL");
  ts_assert_pointer_not_null(box, "Cannot get PAUSED_BOX.");
  ts_assert_pointer_not_null(free_ball, "Cannot get FREE_BALL.");
  ts_assert_pointer_not_null(top_ball, "Cannot get TOP_BALL.");
  ts_assert_pointer_not_null(spinner, "Cannot get SPINNER.");
  ts_assert_pointer_not_null(wheel, "Cannot get WHEEL.");

  // a paused body does not fall
  wb_supervisor_node_pause_physics(box);
  step(1);
  double box_position[3];
  memcpy(box_position, wb_supervisor_node_get_position(box), sizeof(box_position));
  ts_assert_double_in_delta(box_position[2], 1.0, 1e-9, "The paused box has moved before the first step: z = %g.",
                            box_position[2]);

  // a paused robot stops, and its motors keep their target velocity
  step_to(10);
  double wheel_orientation[9];
  memcpy(wheel_orientation, wb_supervisor_node_get_orientation(wheel), sizeof(wheel_orientation));
  step_to(20);
  ts_assert_boolean_equal(fabs(wb_supervisor_node_get_orientation(wheel)[4] - wheel_orientation[4]) > 1e-3,
                          "The wheel does not spin before the pause.");
  wb_supervisor_node_pause_physics(spinner);
  step(1);
  memcpy(wheel_orientation, wb_supervisor_node_get_orientation(wheel), sizeof(wheel_orientation));
  double spinner_position[3];
  memcpy(spinner_position, wb_supervisor_node_get_position(spinner), sizeof(spinner_position));
  step_to(50);
  const double *orientation = wb_supervisor_node_get_orientation(wheel);
  for (int i = 0; i < 9; ++i)
    ts_assert_double_equal(orientation[i], wheel_orientation[i], "The wheel of the paused robot has moved.");
  const double *position = wb_supervisor_node_get_position(spinner);
  for (int i = 0; i < 3; ++i)
    ts_assert_double_equal(position[i], spinner_position[i], "The paused robot has moved.");
  wb_supervisor_node_resume_physics(spinner);
  step_to(65);
  ts_assert_boolean_equal(fabs(wb_supervisor_node_get_orientation(wheel)[4] - wheel_orientation[4]) > 1e-3,
                          "The wheel does not spin again after the robot is resumed.");

  // other bodies fall, and collide with the paused body without waking it up
  position = wb_supervisor_node_get_position(box);
  for (int i = 0; i < 3; ++i)
    ts_assert_double_equal(position[i], box_position[i], "The paused box has moved.");
  position = wb_supervisor_node_get_position(free_ball);
  ts_assert_boolean_equal(position[2] < 0.3, "The free ball has not fallen: z = %g.", position[2]);

  // forces added to a paused body are discarded
  const double up[3] = {0.0, 0.0, 200.0};
  for (int i = 0; i < 15; ++i) {
    wb_supervisor_node_add_force(box, up, false);
    step(1);
  }
  position = wb_supervisor_node_get_position(box);
  for (int i = 0; i < 3; ++i)
    ts_assert_double_equal(position[i], box_position[i], "A force has moved the paused box.");
  position = wb_supervisor_node_get_position(top_ball);
  ts_assert_double_in_delta(position[2], 1.2, 0.01, "The top ball does not lie on the paused box: z = %g.", position[2]);

  // the supervisor can move a paused body, which stays where it is put
  WbFieldRef translation = wb_supervisor_node_get_field(box, "translation");
  const double moved[3] = {0.0, 1.0, 1.0};
  wb_supervisor_field_set_sf_vec3f(translation, moved);
  step(80);
  position = wb_supervisor_node_get_position(box);
  for (int i = 0; i < 3; ++i)
    ts_assert_double_in_delta(position[i], moved[i], 1e-9, "The moved paused box has not stayed in place.");
  position = wb_supervisor_node_get_position(top_ball);
  ts_assert_boolean_equal(position[2] < 0.3, "The top ball has not fallen once the box is moved: z = %g.", position[2]);

  // a resumed body restarts at rest
  wb_supervisor_node_resume_physics(box);
  step(1);
  const double *velocity = wb_supervisor_node_get_velocity(box);
  ts_assert_boolean_equal(velocity[2] < 0.0 && velocity[2] > -0.5,
                          "The resumed box does not restart at rest: vertical velocity %g m/s after one step.", velocity[2]);
  step(10);
  position = wb_supervisor_node_get_position(box);
  ts_assert_boolean_equal(position[2] < moved[2] - 0.01, "The resumed box does not fall: z = %g.", position[2]);

  ts_send_success();
  return EXIT_SUCCESS;
}
