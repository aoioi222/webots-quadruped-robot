#ifndef FOOT_IMPEDANCE_H
#define FOOT_IMPEDANCE_H

#include <stdbool.h>

typedef struct {
    double thigh_m, calf_m, hip_lateral_m;
} FiGeometry;

typedef struct {
    double stiffness[3], damping[3], force_limit_n[3];
} FiGains;

/* Joint coordinates are physical encoder radians; Cartesian axes follow the body. */
bool fi_kinematics(const FiGeometry *g, int side, const double q[3],
                   double position[3], double jacobian[3][3]);
bool fi_impedance(const FiGains *gains, const double target[3], const double target_velocity[3],
                  const double actual[3], const double velocity[3], const double feedforward[3],
                  const double jacobian[3][3], double force[3], double torque[3]);
void fi_gravity(int side, const double q[3], double gravity, double torque[3]);
bool fi_support(const double feet[4][3], const double weights[4], double weight_n, double force_z[4]);
bool fi_project_reference(const FiGeometry *g, int side, double target[3]);

#endif

