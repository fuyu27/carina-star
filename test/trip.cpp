// Drives, parks and walks around on a computer: checks what the star would save.
#include <cstdio>
#include <cstdlib>
#include <functional>
#include "../CarinaStar/config.h"
#include "../CarinaStar/trip.h"
static int bad=0;
struct World{ double star=0, car=0; bool power=true, sky=true; };   // meters along a line
static LatLon at(double m){return {422800000+(int32_t)(m/0.0111194927),-837400000};}
static double rnd(){return rand()/(double)RAND_MAX*2-1;}
struct Result{Parked how=Parked::No;double spot=-1e9,truth=0;int saves=0;uint32_t gpsS=0,when=0;bool moved=false,tapped=false;Phase phase;Trip t;};
// play returns the world at time s. gps needs 5 s after switching on.
Result run(int seconds,std::function<World(int)> play,double range=25,double missRate=0.03,int tapAt=-1,int weak=0){
  Trip t;Result r;int gpsSince=-1;
  for(int s=1;s<seconds;s++){
    World w=play(s); double d=fabs(w.star-w.car);
    if(s==tapAt)t.tapped=true;
    if(t.gpsOn){if(gpsSince<0)gpsSince=s;r.gpsS++;}else gpsSince=-1;
    if((uint32_t)s<t.nextAt)continue;
    Hearing h; h.heard=w.power&&d<range&&rand()/(double)RAND_MAX>missRate; h.rssi=(int)(d<3?-60:-60-20*log10(d/3)*1.6+rnd()*4)-weak;
    h.fix=w.sky&&gpsSince>=0&&s-gpsSince>5; h.pos=at(w.star+rnd()*4); h.errorM=5; h.speed=fabs(play(s).star-play(s-1).star)+rnd()*.1;
    Parked p=t.step(s,h);
    if(p!=Parked::No){r.how=p;r.spot=(t.spot.lat-422800000)*0.0111194927;r.truth=w.car;r.saves++;r.when=s;r.moved=t.moved;r.tapped=t.tapped;r.t=t;}
  }
  r.phase=t.phase;if(!r.saves)r.t=t;return r;
}
void check(bool ok,const char*n,const Result&r){if(!ok)bad++;printf("%-4s %-52s saves %d how %d off %.0f m, gps on %u s\n",ok?"ok":"FAIL",n,r.saves,(int)r.how,r.saves?r.spot-r.truth:0,r.gpsS);}
int main(){
  double worst=0,sum=0;int n=300,fails=0;
  // 10 minute drive, power off at the end, walk away at once
  for(int i=0;i<n;i++){srand(i);int off=600+i%60;auto r=run(1200,[&](int s){World w;w.car=s<off?s*12.0:off*12.0;w.star=s<off+5?w.car:w.car+(s-off-5)*1.4;w.power=s<off;return w;});
    double e=fabs(r.spot-r.truth);if(r.saves!=1)fails++;worst=fmax(worst,e);sum+=e;}
  printf("%s  switched USB: %d of %d wrong, average %.0f m, worst %.0f m\n",fails?"FAIL":"ok  ",fails,n,sum/n,worst);bad+=fails>0||worst>60;
  worst=sum=0;fails=0;
  // USB port stays on after parking
  for(int i=0;i<n;i++){srand(i);int off=600+i%60;auto r=run(1200,[&](int s){World w;w.car=s<off?s*12.0:off*12.0;w.star=s<off+5?w.car:w.car+(s-off-5)*1.4;return w;});
    double e=fabs(r.spot-r.truth);if(r.saves!=1)fails++;worst=fmax(worst,e);sum+=e;}
  printf("%s  always-on USB: %d of %d wrong, average %.0f m, worst %.0f m\n",fails?"FAIL":"ok  ",fails,n,sum/n,worst);bad+=fails>0||worst>60;
  srand(1);
  auto drive=[](int s,int off){World w;w.car=s<off?s*12.0:off*12.0;w.star=s<off+5?w.car:w.car+(s-off-5)*1.4;w.power=s<off;return w;};
  Result r=run(1500,[&](int s){World w=drive(s,600);w.sky=s<560;return w;}); check(r.saves==1&&r.how==Parked::Roughly&&fabs(r.spot-r.truth)<700,"garage: GPS lost 40 s before parking",r);
  r=run(1500,[&](int s){World w=drive(s,600);w.sky=s<400;return w;}); check(r.saves==1&&r.how==Parked::Unknown&&r.t.probablyMoved(),"garage: GPS lost 200 s before parking: does not guess",r);
  r=run(1500,[&](int s){World w=drive(s,250);w.sky=false;return w;}); check(r.saves==1&&r.how==Parked::Unknown,"no GPS all trip: says it does not know",r);
  r=run(1500,[&](int s){World w=drive(s,250);w.sky=s>300;return w;}); check(r.saves==1&&r.how==Parked::Roughly,"GPS only after leaving: rough",r);
  r=run(3600,[&](int s){World w;w.car=0;w.star=0;return w;}); check(r.saves==0&&r.phase==Phase::Resting&&r.gpsS<800,"star left in a parked car with power",r);
  r=run(3600,[&](int s){World w;w.car=0;w.star=s<2000?0:(s-2000)*1.4;return w;}); check(r.saves==1&&!r.moved&&r.t.keepsOld(at(20)),"rested, walks off: old spot at the same place kept",r);
  r=run(7200,[&](int s){World w;w.car=s<2000?0:(s<3500?(s-2000)*12.0:18000);w.star=s<3505?w.car:w.car+(s-3505)*1.4;w.power=s<3500;return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<60,"idles half an hour, then drives and parks",r);
  r=run(4000,[&](int s){World w;w.car=s<2000?0:(s<2300?(s-2000)*12.0:3600);w.star=s<2305?w.car:w.car+(s-2305)*1.4;w.power=s<2300;return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<120,"idles, then a 5 minute drive",r);
  r=run(3000,[&](int s){World w=drive(s,1200);if(s>500&&s<740){w.car=w.star=6000;}else if(s>=740&&s<1200)w.car=w.star=6000+(s-740)*12.0;else if(s>=1200){w.car=11520;w.star=11520+fmax(0,(s-1205)*1.4);}return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<60,"stuck in traffic for 4 minutes",r);
  r=run(2000,[&](int s){World w=drive(s,1200);w.power=s<1200&&!(s>600&&s<606);return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<60,"power blinks for 6 s while driving",r);
  r=run(1200,[&](int s){return drive(s,600);},25,0.03,603); check(r.saves==1&&r.t.keepsOld(at(7203)),"tapped at the car: the tap wins",r);
  check(!r.t.keepsOld(at(0)),"tapped flag does not protect a far spot",r);
  r=run(1200,[&](int s){return drive(s,600);}); check(!r.t.keepsOld(at(7203)),"new trip replaces yesterday's nearby spot",r);
  r=run(86400,[&](int s){World w;w.star=9999;return w;}); check(r.saves==0&&r.gpsS==0,"a day away from the car",r);
  // The field test: GPS works at the old spot, then nothing in the bag until the car is off.
  r=run(1500,[&](int s){World w=drive(s,600);w.sky=s<60||s>612;return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<60,"GPS only at the start and after stopping",r);
  r=run(1500,[&](int s){World w=drive(s,600);w.sky=s<60||s>700;return w;}); check(r.saves==1&&fabs(r.spot-r.truth)<250,"GPS back 100 s after stopping",r);
  double sm=0,wm=0;for(int i=0;i<100;i++){srand(i);r=run(1300,[&](int s){return drive(s,600+i%30);},25,0.1,-1,28);double e=fabs(r.spot-r.truth);sm+=e;wm=fmax(wm,e);}
  printf("weak car unit (-88 dBm in the car): average %.0f m, worst %.0f m\n",sm/100,wm);bad+=wm>60;
  puts(bad?"FAILED":"all passed");return bad!=0;}
