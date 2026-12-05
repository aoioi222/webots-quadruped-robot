#include "foot_impedance.h"
#include <math.h>
#include <stddef.h>

bool fi_kinematics(const FiGeometry *g, int side, const double q[3],
                   double p[3], double j[3][3])
{
    if (!g || !q || !p || !j || (side != -1 && side != 1) ||
        !isfinite(g->thigh_m) || !isfinite(g->calf_m) || !isfinite(g->hip_lateral_m) ||
        g->thigh_m <= 0 || g->calf_m <= 0 || g->hip_lateral_m < 0)
        return false;
    for (int k = 0; k < 3; ++k)
        if (!isfinite(q[k])) return false;
    const double c = cos(q[0]), s = sin(q[0]);
    const double a = side * g->hip_lateral_m;
    const double depth = g->thigh_m*cos(q[1]) + g->calf_m*cos(q[1]-q[2]);
    const double x = -g->thigh_m*sin(q[1]) - g->calf_m*sin(q[1]-q[2]);
    const double dk = g->calf_m*sin(q[1]-q[2]);
    p[0] = x; p[1] = a*c + depth*s; p[2] = a*s-depth*c;
    j[0][0] = 0; j[0][1] = -depth; j[0][2] = g->calf_m*cos(q[1]-q[2]);
    j[1][0] = -a*s+depth*c; j[1][1] = x*s; j[1][2] = dk*s;
    j[2][0] = a*c+depth*s; j[2][1] = -x*c; j[2][2] = -dk*c;
    return true;
}

bool fi_impedance(const FiGains *g, const double target[3], const double target_velocity[3],
                  const double p[3], const double v[3], const double ff[3],
                  const double j[3][3], double force[3], double torque[3])
{
    if (!g || !target || !target_velocity || !p || !v || !ff || !j || !force || !torque)
        return false;
    for (int k = 0; k < 3; ++k) {
        torque[k] = 0;
        if (!isfinite(target[k]) || !isfinite(target_velocity[k]) || !isfinite(p[k]) ||
            !isfinite(v[k]) || !isfinite(ff[k]) || !isfinite(g->stiffness[k]) ||
            !isfinite(g->damping[k]) || !isfinite(g->force_limit_n[k]) ||
            g->stiffness[k] < 0 || g->damping[k] < 0 || g->force_limit_n[k] <= 0)
            return false;
        for (int a = 0; a < 3; ++a) if (!isfinite(j[k][a])) return false;
        double f = g->stiffness[k]*(target[k]-p[k]) +
                   g->damping[k]*(target_velocity[k]-v[k]) + ff[k];
        if (!isfinite(f)) return false;
        force[k] = fmax(-g->force_limit_n[k], fmin(g->force_limit_n[k], f));
    }
    for (int a = 0; a < 3; ++a)
        for (int k = 0; k < 3; ++k) torque[a] += j[k][a]*force[k];
    return true;
}

/* Gravity compensation uses the current Webots link masses and COM positions. */
void fi_gravity(int side, const double q[3], double gravity, double torque[3])
{
    const double thigh_moment = (0.04*0.5+0.07+0.41)*0.0924;
    const double calf_moment = (0.07*0.5+0.41)*0.1025;
    const double depth_moment = thigh_moment*cos(q[1])+calf_moment*cos(q[1]-q[2]);
    const double lateral_moment = side*(0.86*0.01025+(0.04+0.07+0.41)*0.0205);
    torque[0] = gravity*(lateral_moment*cos(q[0])+depth_moment*sin(q[0]));
    torque[1] = gravity*cos(q[0])*(thigh_moment*sin(q[1])+calf_moment*sin(q[1]-q[2]));
    torque[2] = -gravity*cos(q[0])*calf_moment*sin(q[1]-q[2]);
}

/* Weighted static balance enforces total vertical force and zero roll/pitch moment. */
bool fi_support(const double feet[4][3], const double weights[4], double weight_n, double f[4])
{
    if (!feet || !weights || !f || !isfinite(weight_n) || weight_n<0) return false;
    double w[4];
    for (int l=0;l<4;++l) {
        if (!isfinite(weights[l]) || weights[l]<0) return false;
        for (int k=0;k<3;++k) if (!isfinite(feet[l][k])) return false;
        w[l]=weights[l]; f[l]=0;
    }
    for (int pass=0;pass<4;++pass) {
        double m[3][4]={{0}};
        m[0][3]=weight_n;
        for (int l=0;l<4;++l) {
            const double a[3]={1,feet[l][0],feet[l][1]};
            for (int i=0;i<3;++i) for (int j=0;j<3;++j) m[i][j]+=w[l]*a[i]*a[j];
        }
        for (int c=0;c<3;++c) {
            int pivot=c;
            for (int i=c+1;i<3;++i) if (fabs(m[i][c])>fabs(m[pivot][c])) pivot=i;
            if (fabs(m[pivot][c])<1e-10) return false;
            for (int k=c;k<4;++k) { double tmp=m[c][k]; m[c][k]=m[pivot][k]; m[pivot][k]=tmp; }
            const double scale=m[c][c];
            for (int k=c;k<4;++k) m[c][k]/=scale;
            for (int i=0;i<3;++i) if (i!=c) {
                const double factor=m[i][c];
                for (int k=c;k<4;++k) m[i][k]-=factor*m[c][k];
            }
        }
        int negative=-1;
        for (int l=0;l<4;++l) {
            f[l]=w[l]*(m[0][3]+feet[l][0]*m[1][3]+feet[l][1]*m[2][3]);
            if (!isfinite(f[l])) return false;
            if (f[l]<-1e-6 && (negative<0 || f[l]<f[negative])) negative=l;
        }
        if (negative<0) {
            for (int l=0;l<4;++l) f[l]=fmax(0,f[l]);
            return true;
        }
        w[negative]=0;
    }
    return false;
}

/* Project Cartesian references into the physical encoder limits of this model. */
bool fi_project_reference(const FiGeometry *g, int side, double target[3])
{
    if (!g || !target || (side!=-1 && side!=1)) return false;
    for (int k=0;k<3;++k) if (!isfinite(target[k])) return false;
    const double a=side*g->hip_lateral_m;
    const double d=sqrt(fmax(1e-8,target[1]*target[1]+target[2]*target[2]-a*a));
    double q[3];
    q[0]=atan2(target[1],-target[2])-atan2(a,d);
    q[0]=fmax(-0.2617,fmin(0.2617,q[0]));
    const double cosine=(target[0]*target[0]+d*d-g->thigh_m*g->thigh_m-g->calf_m*g->calf_m)/(2*g->thigh_m*g->calf_m);
    q[2]=acos(fmax(-1,fmin(1,cosine)));
    q[2]=fmax(0.6110,fmin(2.1815,q[2]));
    q[1]=atan2(-target[0],d)+atan2(g->calf_m*sin(q[2]),g->thigh_m+g->calf_m*cos(q[2]));
    q[1]=fmax(0.2741,fmin(1.2059,q[1]));
    double jacobian[3][3];
    return fi_kinematics(g,side,q,target,jacobian);
}
