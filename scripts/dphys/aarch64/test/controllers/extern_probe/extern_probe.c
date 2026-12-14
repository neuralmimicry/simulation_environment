/* SPDX-FileCopyrightText: masterkiga
 * SPDX-License-Identifier: MIT */
/* Minimal NAO controller usable as a normal or an <extern> controller. */
#include <stdio.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

int main(void) {
  wb_robot_init();
  const int step = 4 * (int)wb_robot_get_basic_time_step();
  printf("extern_probe: robot '%s' basicTimeStep=%g devices=%d supervisor=%d\n", wb_robot_get_name(),
         wb_robot_get_basic_time_step(), wb_robot_get_number_of_devices(), wb_robot_get_supervisor());
  fflush(stdout);
  WbDeviceTag head = wb_robot_get_device("HeadYaw");
  for (int i = 1; i <= 250 && wb_robot_step(step) != -1; i++) {
    if (head)
      wb_motor_set_position(head, (i / 50) % 2 ? 0.5 : -0.5);
    if (i % 50 == 0) {
      printf("extern_probe: step %d sim time %.3f s\n", i, wb_robot_get_time());
      fflush(stdout);
    }
  }
  printf("extern_probe: DONE sim time %.3f s\n", wb_robot_get_time());
  fflush(stdout);
  if (wb_robot_get_supervisor()) {
    wb_supervisor_simulation_quit(0);
    wb_robot_step(step);
  }
  wb_robot_cleanup();
  return 0;
}
