// Old and new direction tracking on the same noisy, shaky readings.
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "../CarinaStar/geo.h"
namespace oldc {
#include "compass_v6.h"
}
#include "../CarinaStar/compass.h"
static double gs(){double s=0;for(int i=0;i<12;i++)s+=rand()/(double)RAND_MAX;return s-6;}
static oldc::Vec3 o(Vec3 v){return {v.x,v.y,v.z};}
static Vec3 rot(Vec3 v,Vec3 k,float a){return v*cosf(a)+cross(k,v)*sinf(a)+k*(dot(k,v)*(1-cosf(a)));}
// yaw(t) in deg, pitch/roll wobble, walking shake
void run(const char*n,float yawRate,float wobble,float shake,float gyroBias,float magNoise,bool turning){
  Attitude a;oldc::Attitude b;double sa=0,sb=0,ma=0,mb=0,ja=0,jb=0;int c=0;float pa=0,pb=0;
  Vec3 E={1,0,0},N={0,1,0},U={0,0,1};float T=0;
  auto pose=[&](float t,Vec3*r){float yaw=turning?60*sinf(t*.6f):yawRate*t;float p=wobble*sinf(t*1.7f*6.28f)*.5f+wobble*sinf(t*.9f),q=wobble*cosf(t*1.1f);
    Vec3 e=E,n=N,u=U; auto w=[&](Vec3 k,float d){e=rot(e,k,d/DEG);n=rot(n,k,d/DEG);u=rot(u,k,d/DEG);}; w({1,0,0},p);w({0,1,0},q);w({0,0,1},-yaw);
    r[0]=e;r[1]=n;r[2]=u;return yaw;};   // r = body axes in the world
  srand(3);float dt=0.025f;
  for(int i=0;i<4800;i++){T=i*dt;Vec3 r1[3],r2[3];float yaw=pose(T,r1);pose(T+0.001f,r2);
    // body rate from the pose change
    Vec3 w={dot((r2[1]-r1[1]),r1[2])*1000,dot((r2[2]-r1[2]),r1[0])*1000,dot((r2[0]-r1[0]),r1[1])*1000};
    Vec3 lin={shake*(float)sin(T*11.3),shake*0.7f*(float)sin(T*5.6+1),shake*1.3f*(float)sin(T*11.3+.5)};
    Vec3 f=Vec3{0,0,1}+lin,B={0,18,-51};
    Vec3 acc={dot(r1[0],f)+0.004f*(float)gs(),dot(r1[1],f)+0.004f*(float)gs(),dot(r1[2],f)+0.004f*(float)gs()};
    Vec3 gy=w*DEG+Vec3{gyroBias,-gyroBias,gyroBias};gy=gy+Vec3{(float)gs(),(float)gs(),(float)gs()}*0.15f;
    Vec3 m={dot(r1[0],B)+magNoise*(float)gs(),dot(r1[1],B)+magNoise*(float)gs(),dot(r1[2],B)+magNoise*(float)gs()};
    a.update(acc,gy,m,dt,true,54);
    if(i%3==0)b.update(o(acc),o(gy),o(m),dt*3,true);
    if(T<15||i%3)continue;
    float ha=wrap180(a.heading({0,1,0})-yaw),hb=wrap180(b.heading({0,1,0})-yaw);
    sa+=ha*ha;sb+=hb*hb;ma=fmax(ma,fabs(ha));mb=fmax(mb,fabs(hb));ja+=fabs(ha-pa);jb+=fabs(hb-pb);pa=ha;pb=hb;c++;}
  printf("%-34s before: typical %4.1f worst %5.1f jump %4.2f | now: typical %4.1f worst %5.1f jump %4.2f deg\n",n,sqrt(sb/c),mb,jb/c,sqrt(sa/c),ma,ja/c);
}
int main(){run("on a table",0,0,0,2,1.0,false);run("on a table, noisy magnet reading",0,0,0,2,4,false);run("held in a hand",0,4,0.03,2,1.0,false);run("walking",0,6,0.2,2,1.0,false);run("walking, noisy",0,6,0.2,2,3,false);run("walking and turning",0,6,0.2,2,1,true);run("turning in place",0,4,0.03,2,1,true);
 // time to settle
 Attitude a;for(int i=0;i<400;i++){a.update({0,0,1},{0,0,5},{0,18,-51},0.025f,true,54);if(i%80==79)printf("drift 5 deg/s, %d s after start: %.1f deg off\n",(i+1)/40,wrap180(a.heading({0,1,0})));}
 {Attitude k;for(int i=0;i<800;i++){bool after=i>=400;k.update(after?Vec3{0,.7f,.7f}:Vec3{0,0,1},{},after?Vec3{-18,-36,-36}:Vec3{0,18,-51},.025f,true,54);if(i==399||i==440||i==560||i==799)printf("knock test %.0f s: heading %.0f, up %.2f\n",i*.025f,k.heading({0,.7f,-.7f}),k.up().y);}}
 MountFinder f;for(int i=0;i<100;i++)f.add({0,0,1},{},.025f);for(int i=0;i<100;i++)f.add({0.0f,0.98f,0.17f},{},.025f);printf("mount stage %d forward %.2f %.2f %.2f\n",f.stage(),f.forward().x,f.forward().y,f.forward().z);}
