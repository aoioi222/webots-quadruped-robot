#include "foot_impedance.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/robot.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/inertial_unit.h>
#include <webots/supervisor.h>

enum { STEP_MS = 5, LEGS = 4, AXES = 3 };
static const double DT = 0.005, PI = 3.141592653589793;
static const char *names[] = {"FL", "FR", "RL", "RR"};
static const char *axes[] = {"HAA", "HFE", "KFE"};
static const FiGeometry geometry = {0.0924, 0.1025, 0.0205};
static const FiGains stance_gains = {{400, 400, 6000}, {8, 8, 60}, {6, 5, 55}};
static const FiGains swing_gains = {{450, 450, 650}, {8, 8, 10}, {12, 12, 18}};

typedef struct {
    WbDeviceTag motor[3], sensor[3], wheel;
    WbNodeRef solid;
    double previous[3], iq[3], nominal[3], last_target[3];
    double recovery[3];
    bool initialized;
} Leg;

static double clamp(double x, double limit) { return fmax(-limit, fmin(limit, x)); }
static double smooth(double u) { u=fmax(0,fmin(1,u)); return u*u*(3-2*u); }

/* The magnitude may fall immediately; reversals restart the rise budget at zero. */
static double limit_current(double request, double previous)
{
    const double prior = previous*request > 0 ? fabs(previous) : 0;
    return copysign(fmin(fmin(fabs(request)/0.67, 1.5), prior+6*DT), request);
}

static WbDeviceTag device(const char *name)
{
    WbDeviceTag tag=wb_robot_get_device(name);
    if (!tag) { fprintf(stderr,"Missing device %s\n",name); exit(2); }
    return tag;
}

int main(void)
{
    wb_robot_init();
    if (!wb_robot_get_supervisor() || fabs(wb_robot_get_basic_time_step()-STEP_MS)>1e-9) {
        fprintf(stderr,"Foot impedance requires Supervisor and 5 ms physics\n"); return 2;
    }
    Leg legs[LEGS]={0};
    WbNodeRef dog=wb_supervisor_node_get_self();
    WbDeviceTag imu=device("imu");
    wb_inertial_unit_enable(imu, STEP_MS);
    wb_keyboard_enable(STEP_MS);
    WbNodeRef load=wb_supervisor_node_get_from_def("IMPEDANCE_LOAD");
    WbFieldRef gravity_field=load ? wb_supervisor_node_get_field(load,"gravity") : NULL;
    for (int l=0;l<LEGS;++l) {
        char name[80];
        for (int a=0;a<AXES;++a) {
            snprintf(name,sizeof name,"%s_%s",axes[a],names[l]); legs[l].motor[a]=device(name);
            snprintf(name,sizeof name,"%s_%s_sensor",axes[a],names[l]); legs[l].sensor[a]=device(name);
            wb_position_sensor_enable(legs[l].sensor[a],STEP_MS);
            wb_motor_set_torque(legs[l].motor[a],0);
        }
        snprintf(name,sizeof name,"WHEEL_%s",names[l]); legs[l].wheel=device(name);
        wb_motor_set_position(legs[l].wheel,INFINITY);
        wb_motor_set_velocity(legs[l].wheel,0);
        snprintf(name,sizeof name,"WHEEL_%s_SOLID",names[l]);
        legs[l].solid=wb_supervisor_node_get_from_proto_def(dog,name);
        if (!legs[l].solid) return 2;
        wb_supervisor_node_enable_contact_points_tracking(legs[l].solid,STEP_MS,false);
    }
    FILE *trace=fopen("impedance.csv","w");
    if (!trace) return 2;
    fputs("t,leg,x,y,z,roll,pitch,yaw,gravity,swing,obstacle,collision_latched,enabled,contact,px,py,pz,tx,ty,tz,fx,fy,fz,q0,q1,q2,iq0,iq1,iq2,wheel_cmd,fk_error\n",trace);
    bool enabled=true, blocked=false, fault=false;
    double phase=0, amplitude=0, command[3]={0}, collision_time=-1;
    int blocked_leg=-1;
    const char *test=getenv("FI_TEST_MOVE");
    const char *duration_text=getenv("FI_TEST_DURATION");
    const double duration=duration_text ? strtod(duration_text,NULL) : 0;
    const double nominal_q[3]={0,0.414160932,0.7853981634};
    double unused[3][3];
    for (int l=0;l<LEGS;++l)
        fi_kinematics(&geometry,l%2 ? -1 : 1,nominal_q,legs[l].nominal,unused);
    while (wb_robot_step(STEP_MS)!=-1) {
        const double now=wb_robot_get_time();
        bool keys[128]={0}; int key;
        while ((key=wb_keyboard_get_key())!=-1) { key&=WB_KEYBOARD_KEY; if (key<128) keys[key]=true; }
        if (test && *test && now>=6 && now<10 && (unsigned char)*test<128) keys[(unsigned char)*test]=true;
        if (keys[27]) enabled=false;
        if (keys['I'] && !fault) { enabled=true; blocked=false; blocked_leg=-1; }
        double target_cmd[3]={0};
        if (enabled && !blocked && now>=3.5) {
            target_cmd[0]=(double)keys['W']-keys['S'];
            target_cmd[1]=(double)keys['A']-keys['D'];
            target_cmd[2]=(double)keys['Q']-keys['E'];
        }
        for (int a=0;a<3;++a) command[a]+=clamp(target_cmd[a]-command[a],DT*2);
        const bool moving=fabs(command[0])+fabs(command[1])+fabs(command[2])>1e-4;
        amplitude+=clamp((moving ? 1.0 : 0.0)-amplitude,DT*2);
        if (!blocked && amplitude>=0.99) phase=fmod(phase+DT/4.0,1.0);
        if (amplitude==0) phase=0;
        double gravity=9.81;
        if (gravity_field) {
            gravity=9.81*smooth((now-1.5)/2.0);
            if (now<=3.505) wb_supervisor_field_set_sf_float(gravity_field,gravity);
        }
        const double *r=wb_supervisor_node_get_orientation(dog);
        const double *body=wb_supervisor_node_get_position(dog);
        const double *att=wb_inertial_unit_get_roll_pitch_yaw(imu);
        if (!isfinite(att[0]) || !isfinite(att[1]) || fabs(att[0])>0.5 || fabs(att[1])>0.5 || body[2]<0.13) {
            if (!fault) fprintf(stderr,"Safety stop at %.3f s\n",now);
            enabled=false; fault=true;
        }
        const double offsets[]={0,0.5,0.75,0.25};
        double unload[4]={0},support_feet[4][3],support_weights[4],support_force[4];
        for (int l=0;l<LEGS;++l) {
            const double p=fmod(phase+offsets[l],1.0);
            if (!blocked && amplitude>0 && p<0.18) unload[l]=amplitude*pow(sin(PI*p/0.18),2);
            double q[3],j[3][3];
            for (int a=0;a<3;++a) q[a]=wb_position_sensor_get_value(legs[l].sensor[a]);
            if (!fi_kinematics(&geometry,l%2 ? -1 : 1,q,support_feet[l],j)) { enabled=false; fault=true; }
            support_feet[l][0]+=l<2 ? 0.17 : -0.17;
            support_feet[l][1]+=l%2 ? -0.0745 : 0.0745;
            support_weights[l]=pow(1-unload[l],2);
        }
        if (!fi_support((const double (*)[3])support_feet,support_weights,7.0*gravity,support_force)) {
            enabled=false; fault=true; memset(support_force,0,sizeof support_force);
        }
        for (int l=0;l<LEGS;++l) {
            Leg *leg=&legs[l]; const int side=l%2 ? -1 : 1;
            const double front=l<2 ? 1 : -1;
            double q[3],dq[3],p[3],j[3][3],v[3]={0},target[3],tv[3]={0};
            for (int a=0;a<3;++a) {
                q[a]=wb_position_sensor_get_value(leg->sensor[a]);
                dq[a]=leg->initialized ? (q[a]-leg->previous[a])/DT : 0;
                leg->previous[a]=q[a];
            }
            bool valid=fi_kinematics(&geometry,side,q,p,j);
            if (!valid) { enabled=false; fault=true; memset(p,0,sizeof p); memset(j,0,sizeof j); }
            for (int k=0;k<3;++k) for (int a=0;a<3;++a) v[k]+=j[k][a]*dq[a];
            const double local=fmod(phase+offsets[l],1.0), swing_fraction=0.18;
            const bool swing=amplitude>0 && local<swing_fraction && !blocked;
            const double u=swing ? local/swing_fraction : (local-swing_fraction)/(1-swing_fraction);
            const double sweep=swing ? -1+2*smooth(u) : 1-2*smooth(u);
            const double stride_x=0.006*command[0]-side*0.004*command[2];
            const double stride_y=0.006*command[1]+front*0.006*command[2];
            memcpy(target,leg->nominal,sizeof target);
            target[0]+=amplitude*0.002*cos(4*PI*(phase-0.09));
            target[1]+=amplitude*0.015*cos(2*PI*(phase-0.09)+PI/4);
            target[0]+=stride_x*sweep;
            target[1]+=stride_y*sweep;
            target[2]-=amplitude*0.0035;
            target[2]+=swing ? amplitude*0.020*sin(PI*u)*sin(PI*u) : 0;
            int contacts=0; bool obstacle=false,contact=false;
            double obstacle_direction[3]={0};
            const WbContactPoint *points=wb_supervisor_node_get_contact_points(leg->solid,false,&contacts);
            for (int n=0;n<contacts;++n) {
                contact=true;
                if (points[n].point[2]>0.006) {
                    obstacle=true;
                    const double *center=wb_supervisor_node_get_position(leg->solid);
                    for (int k=0;k<3;++k) {
                        obstacle_direction[k]=0;
                        for (int a=0;a<3;++a) obstacle_direction[k]+=r[3*a+k]*(points[n].point[a]-center[a]);
                    }
                }
            }
            if (swing && obstacle && !blocked && now>4) {
                blocked=true; blocked_leg=l; collision_time=now;
                memcpy(leg->recovery,p,sizeof p);
                const double distance=hypot(obstacle_direction[0],hypot(obstacle_direction[1],obstacle_direction[2]));
                if (distance>1e-6)
                    for (int k=0;k<3;++k) leg->recovery[k]-=0.012*obstacle_direction[k]/distance;
                fprintf(stdout,"Obstacle: %s at %.3f s, retract then stop\n",names[l],now); fflush(stdout);
            }
            if (blocked) {
                if (l==blocked_leg && now-collision_time<0.35) memcpy(target,leg->recovery,sizeof target);
                else memcpy(target,leg->nominal,sizeof target);
            }
            if (!fi_project_reference(&geometry,side,target)) { enabled=false; fault=true; }
            for (int k=0;k<3;++k) {
                tv[k]=leg->initialized ? clamp((target[k]-leg->last_target[k])/DT,0.25) : 0;
                leg->last_target[k]=target[k];
            }
            double ff[3],force[3]={0},torque[3]={0},comp[3];
            /* Downward actuator force balances the desired upward ground reaction. */
            for (int k=0;k<3;++k) ff[k]=-support_force[l]*r[6+k];
            const FiGains *g=(blocked && l==blocked_leg && now-collision_time<0.35) ? &swing_gains : &stance_gains;
            valid=valid && fi_impedance(g,target,tv,p,v,ff,(const double (*)[3])j,force,torque);
            fi_gravity(side,q,gravity,comp);
            for (int a=0;a<3;++a) {
                if (!valid || !isfinite(torque[a]) || !isfinite(comp[a])) { enabled=false; fault=true; }
                leg->iq[a]=enabled ? limit_current(torque[a]+comp[a]-0.20*dq[a],leg->iq[a]) : 0;
                wb_motor_set_torque(leg->motor[a],0.67*leg->iq[a]);
            }
            /* Supervisor pose is logged only to verify kinematics and physical outcomes. */
            const double *wp=wb_supervisor_node_get_position(leg->solid);
            double fk_error=0;
            for (int k=0;k<3;++k) {
                double actual=0;
                for (int a=0;a<3;++a) actual+=r[a*3+k]*(wp[a]-body[a]);
                const double hip=k==0 ? front*0.17 : k==1 ? side*0.0745 : 0;
                fk_error=fmax(fk_error,fabs(actual-(p[k]+hip)));
            }
            fprintf(trace,"%.3f,%s,%.8f,%.8f,%.8f,%.7f,%.7f,%.7f,%.5f,%d,%d,%d,%d,%d",now,names[l],body[0],body[1],body[2],att[0],att[1],att[2],gravity,swing,obstacle,blocked,enabled,contact);
            for (int k=0;k<3;++k) fprintf(trace,",%.8f",p[k]);
            for (int k=0;k<3;++k) fprintf(trace,",%.8f",target[k]);
            for (int k=0;k<3;++k) fprintf(trace,",%.8f",force[k]);
            for (int k=0;k<3;++k) fprintf(trace,",%.8f",q[k]);
            for (int k=0;k<3;++k) fprintf(trace,",%.8f",leg->iq[k]);
            fprintf(trace,",0,%.9f\n",fk_error);
            leg->initialized=true;
        }
        if (duration>0 && now>=duration) { wb_supervisor_simulation_quit(fault ? 1 : 0); break; }
    }
    fclose(trace); wb_robot_cleanup(); return fault ? 1 : 0;
}
