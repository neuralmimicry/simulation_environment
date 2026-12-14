/* SPDX-FileCopyrightText: masterkiga
 * SPDX-License-Identifier: MIT */
/* Keeps the NAO's physics island awake (no auto-disable): sinusoidal head and arm targets every 32 ms. */
#include <math.h>
#include <webots/motor.h>
#include <webots/robot.h>

int main(void) {
  wb_robot_init();
  const int step = 4 * (int)wb_robot_get_basic_time_step();
  WbDeviceTag head = wb_robot_get_device("HeadYaw");
  WbDeviceTag lsp = wb_robot_get_device("LShoulderPitch");
  WbDeviceTag rsp = wb_robot_get_device("RShoulderPitch");
  while (wb_robot_step(step) != -1) {
    const double t = wb_robot_get_time(), w = 2.0 * M_PI * 0.5;
    wb_motor_set_position(head, 1.0 * sin(w * t));
    wb_motor_set_position(lsp, 1.4 + 0.5 * sin(w * t));
    wb_motor_set_position(rsp, 1.4 - 0.5 * sin(w * t));
  }
  wb_robot_cleanup();
  return 0;
}
