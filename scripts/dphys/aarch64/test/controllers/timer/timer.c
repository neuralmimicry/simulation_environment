/* SPDX-FileCopyrightText: masterkiga
 * SPDX-License-Identifier: MIT */
/* Supervisor that measures the --mode=fast speed factor: steps 1 s of sim time per controller
 * step (physics still runs at basicTimeStep), prints progress, quits at the target sim time. */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

static double now(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv) {
  wb_robot_init();
  const double target = argc > 1 ? atof(argv[1]) : 60.0;
  const int step = 1000;
  WbNodeRef nao = wb_supervisor_node_get_from_def("NAO");
  printf("timer: start basicTimeStep=%g ms target=%g s\n", wb_robot_get_basic_time_step(), target);
  fflush(stdout);
  const double t0 = now();
  while (wb_robot_step(step) != -1) {
    const double sim = wb_robot_get_time();
    const double wall = now() - t0;
    if (((int)(sim + 0.5)) % 10 == 0) {
      const double *p = nao ? wb_supervisor_node_get_position(nao) : NULL;
      const double *v = nao ? wb_supervisor_node_get_velocity(nao) : NULL;
      printf("timer: sim=%.3f s wall=%.3f s speed=%.2fx nao_z=%.5f nao_vz=%.2e\n", sim, wall, sim / wall, p ? p[2] : 0.0,
             v ? v[2] : 0.0);
      fflush(stdout);
    }
    if (sim >= target - 1e-9) {
      printf("timer: DONE sim=%.3f wall=%.3f speed_factor=%.3f\n", sim, wall, sim / wall);
      if (nao) {
        const double *p = wb_supervisor_node_get_position(nao);
        printf("timer: NAO position %.5f %.5f %.5f\n", p[0], p[1], p[2]);
      }
      fflush(stdout);
      wb_supervisor_simulation_quit(0);
      wb_robot_step(step);
      break;
    }
  }
  wb_robot_cleanup();
  return 0;
}
