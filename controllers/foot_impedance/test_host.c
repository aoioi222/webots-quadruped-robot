#include "foot_impedance.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    const FiGeometry g={0.0924,0.1025,0.0205};
    double maximum=0;
    for (int side=-1;side<=1;side+=2)
        for (int n=0;n<100;++n) {
            double q[3]={-0.2+0.004*n,0.3+0.008*n,0.65+0.014*n};
            double p[3],j[3][3]; assert(fi_kinematics(&g,side,q,p,j));
            for (int a=0;a<3;++a) {
                double plus[3],minus[3],temp[3][3];
                q[a]+=1e-6; assert(fi_kinematics(&g,side,q,plus,temp));
                q[a]-=2e-6; assert(fi_kinematics(&g,side,q,minus,temp)); q[a]+=1e-6;
                for (int k=0;k<3;++k) maximum=fmax(maximum,fabs((plus[k]-minus[k])/2e-6-j[k][a]));
            }
            const FiGains gains={{400,500,600},{8,9,10},{30,30,40}};
            const double target[3]={0,side*0.0205,-0.18},zero[3]={0},dq[3]={0.2,-0.3,0.4};
            double force[3],torque[3];
            assert(fi_impedance(&gains,target,zero,p,zero,zero,(const double (*)[3])j,force,torque));
            double joint_power=0,cartesian_power=0;
            for (int a=0;a<3;++a) joint_power+=torque[a]*dq[a];
            for (int k=0;k<3;++k) for (int a=0;a<3;++a) cartesian_power+=force[k]*j[k][a]*dq[a];
            assert(fabs(joint_power-cartesian_power)<1e-12);
            p[0]=NAN;
            assert(!fi_impedance(&gains,target,zero,p,zero,zero,(const double (*)[3])j,force,torque));
        }
    assert(maximum<1e-8);
    const double feet[4][3]={{.17,.095,0},{.17,-.095,0},{-.17,.095,0},{-.17,-.095,0}};
    for (int swing=-1;swing<4;++swing) {
        double weights[4]={1,1,1,1},forces[4],sum=0,mx=0,my=0;
        if (swing>=0) weights[swing]=0;
        assert(fi_support(feet,weights,68.67,forces));
        for (int l=0;l<4;++l) { sum+=forces[l]; mx+=feet[l][0]*forces[l]; my+=feet[l][1]*forces[l]; assert(forces[l]>=0); }
        assert(fabs(sum-68.67)<1e-6 && fabs(mx)<1e-6 && fabs(my)<1e-6);
        if (swing>=0) assert(forces[swing]==0);
    }
    printf("PASS: 200 poses, numerical Jacobian max error %.3g; virtual work and invalid input\n",maximum);
    return 0;
}
