#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/supervisor.h>
#include "edulite05_current.h"

int main(int argc, char **argv) {
  wb_robot_init();
  if (argc != 4 || wb_robot_get_basic_time_step() != 5) return EXIT_FAILURE;
  const int ramp = strcmp(argv[3], "ramp") == 0, servo = strcmp(argv[3], "servo") == 0;
  WbFieldRef gravity = wb_supervisor_node_get_field(wb_supervisor_node_get_from_def("WI"),"gravity");
  const double target[] = {0, atof(argv[1]), atof(argv[2])};
  const char *axes[] = {"HAA", "HFE", "KFE"}, *legs[] = {"FL", "FR", "RL", "RR"};
  WbDeviceTag motor[12], sensor[12];
  double previous[12];
  float current[12] = {0};
  FILE *out = fopen("trace.csv", "w");
  if (!out) return EXIT_FAILURE;
  fprintf(out,"step,leg,axis,height_m,roll_deg,pitch_deg,error_deg,speed_rad_s,request_nm,iq_a\n");
  for (int i = 0; i < 12; ++i) {
    char name[64];
    snprintf(name,sizeof name,"%s_%s",axes[i%3],legs[i/3]);
    motor[i] = wb_robot_get_device(name);
    snprintf(name,sizeof name,"%s_%s_sensor",axes[i%3],legs[i/3]);
    sensor[i] = wb_robot_get_device(name);
    wb_position_sensor_enable(sensor[i],5);
    if (servo) wb_motor_set_position(motor[i],target[i%3]);
    else wb_motor_set_torque(motor[i],0);
    previous[i] = target[i%3];
    if (i%3 == 0) {
      snprintf(name,sizeof name,"WHEEL_%s",legs[i/3]);
      wb_motor_set_torque(wb_robot_get_device(name),0);
    }
  }
  WbNodeRef robot = wb_supervisor_node_get_self();
  const double deg = 180.0/acos(-1.0);
  for (int step = ramp ? -399 : 1; step <= 1000; ++step) {
    if (ramp && step <= 1) wb_supervisor_field_set_sf_float(gravity, 9.81*fmin(1,(step+399)/400.0));
    if (wb_robot_step(5) == -1) return EXIT_FAILURE;
    double z = wb_supervisor_node_get_position(robot)[2];
    const double *R = wb_supervisor_node_get_orientation(robot);
    double roll = atan2(R[7],R[8])*deg, pitch = atan2(-R[6],hypot(R[7],R[8]))*deg;
    for (int i=0; i<12; ++i) {
      double q = wb_position_sensor_get_value(sensor[i]);
      double speed = (q-previous[i])/.005, err = target[i%3]-q;
      double tau = 8*err-.35*speed;
      current[i] = EduLite05_LimitCurrent(tau,6,.67f,1.5f,current[i],6,.005f);
      if (!servo) wb_motor_set_torque(motor[i], .67*current[i]);
      else current[i] = 0;
      if (step > 0) fprintf(out,"%d,%s,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",step,legs[i/3],axes[i%3],z,roll,pitch,err*deg,speed,tau,current[i]);
      previous[i] = q;
    }
  }
  fclose(out);
  wb_supervisor_simulation_quit(0);
  wb_robot_cleanup();
  return EXIT_SUCCESS;
}
