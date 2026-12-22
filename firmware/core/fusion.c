#include "fusion.h"
#include <math.h>

static const double rad = 0.017453292519943295;

bool mount_valid(const float m[9])
{
    for (int i=0; i<3; ++i) {
        for (int j=0; j<3; ++j) {
            double dot = 0;
            for (int k=0; k<3; ++k) dot += m[3*i+k]*m[3*j+k];
            if (!isfinite(dot) || fabs(dot-(i==j)) > .001) return false;
        }
    }
    return m[0]*(m[4]*m[8]-m[5]*m[7])-m[1]*(m[3]*m[8]-m[5]*m[6])
         + m[2]*(m[3]*m[7]-m[4]*m[6]) > .999;
}

static double norm(const double a[3])
{
    return sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
}

static void observe(Fusion *f, const double w[3])
{
    const double a=f->q[0], b=f->q[1], c=f->q[2], d=f->q[3];
    const double hx=1-2*(c*c+d*d), hy=2*(a*d+b*c);
    const double yaw=atan2(hy,hx)/rad;
    const double pitch=atan2(2*(a*c-b*d),hypot(hx,hy));
    const double roll=atan2(2*(a*b+c*d),1-2*(b*b+c*c));
    f->singular = fabs(pitch) >= 70*rad || fabs(roll) >= 60*rad;
    f->yaw += remainder(yaw-f->last_yaw,360.);
    f->last_yaw=yaw;
    f->pitch=pitch/rad;
    f->rate[0] = f->singular ? 0 : (w[1]*sin(roll)+w[2]*cos(roll))/cos(pitch);
    f->rate[1] = w[1]*cos(roll)-w[2]*sin(roll);
}

bool fusion_update(Fusion *f, const float mount[9], const float accel[3],
                   const float gyro[3], uint32_t us)
{
    double down[3]={0}, w[3]={0};
    for (int i=0; i<3; ++i) {
        if (!isfinite(accel[i]) || !isfinite(gyro[i]) ||
            fabs(gyro[i])>=249 || fabs(accel[i])>=5.95) goto reject;
        for (int j=0; j<3; ++j) {
            down[i] -= mount[3*i+j]*accel[j];
            w[i] += mount[3*i+j]*gyro[j];
        }
    }
    double g=norm(down);
    if (!isfinite(g) || g<.2 || g>3 || !isfinite(norm(w))) goto reject;
    for (int i=0; i<3; ++i) down[i]/=g;
    uint32_t dt_us=us-f->us;
    if (f->count && dt_us<2000) return false;
    if (f->count && dt_us>16000) goto reject;
    f->us=us;
    ++f->count;
    if (!f->ready) {
        if (fabs(g-1)>.04 || norm(w)>1.5) {
            f->steady=0;
            return true;
        }
        /* Reject oscillation that averages to zero even when every
           individual rate is inside the startup gate. */
        if (!f->steady) f->gyro_m2=0;
        ++f->steady;
        for (int i=0; i<3; ++i) {
            double difference=w[i]-f->bias[i];
            f->bias[i]+=difference/f->steady;
            f->gyro_m2+=difference*(w[i]-f->bias[i]);
        }
        if (f->steady < 400) return true;
        if (f->gyro_m2 > .2*.2*(f->steady-1)) {
            f->steady=0;
            return true;
        }
        for (int i=0; i<3; ++i) f->trim[i]=0;
        f->quiet_us=0;
        const double r=atan2(down[1],down[2])*.5;
        const double p=atan2(-down[0],hypot(down[1],down[2]))*.5;
        f->q[0]=cos(r)*cos(p); f->q[1]=sin(r)*cos(p);
        f->q[2]=cos(r)*sin(p); f->q[3]=-sin(r)*sin(p);
        f->yaw=f->last_yaw=0;
        f->ready=true;
        observe(f,(double[3]){0});
        return true;
    }
    const double a=f->q[0], b=f->q[1], c=f->q[2], d=f->q[3];
    double estimate[3]={2*(b*d-a*c),2*(a*b+c*d),1-2*(b*b+c*c)};
    double delta[3]={0}, innovation[3];
    for (int i=0; i<3; ++i) {
        w[i]-=f->bias[i];
        int j=(i+1)%3, k=(i+2)%3;
        innovation[i]=down[j]*estimate[k]-down[k]*estimate[j];
    }
    /* Estimate only the tilt component. Gravity gives no heading
       reference. Disable adaptation during motion or large corrections. */
    if (fabs(g-1)<.015 && norm(w)<.5 && norm(innovation)<.006) {
        if (f->quiet_us<2000000u) f->quiet_us+=dt_us;
        else {
            for (int i=0; i<3; ++i)
                f->trim[i]-=.12*innovation[i]*1e-6*dt_us/rad;
            const double size=norm(f->trim);
            if (size>.25)
                for (int i=0; i<3; ++i) f->trim[i]*=.25/size;
        }
    } else f->quiet_us=0;
    for (int i=0; i<3; ++i) {
        w[i]-=f->trim[i];
        double corr=fabs(g-1)<.1 ? 1.6*innovation[i] : 0;
        delta[i]=(w[i]*rad+corr)*.5e-6*dt_us;
    }
    const double x=delta[0], y=delta[1], z=delta[2];
    f->q[0]=a-b*x-c*y-d*z;
    f->q[1]=b+a*x+c*z-d*y;
    f->q[2]=c+a*y+d*x-b*z;
    f->q[3]=d+a*z+b*y-c*x;
    double qn=0;
    for (int i=0; i<4; ++i) qn+=f->q[i]*f->q[i];
    if (!isfinite(qn) || qn<.01) goto reject;
    qn=sqrt(qn);
    for (int i=0; i<4; ++i) f->q[i]/=qn;
    observe(f,w);
    return true;
reject:
    f->ready=false;
    f->steady=0;
    f->us=us;
    return false;
}
