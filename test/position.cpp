// Saves a spot, walks away and back with realistic GPS error, old way against new way.
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <algorithm>
#include "../CarinaStar/config.h"
#include "../CarinaStar/gps.h"
#include "../CarinaStar/position.h"
static double gs(){double s=0;for(int i=0;i<12;i++)s+=rand()/(double)RAND_MAX;return s-6;}
static double med(std::vector<double>v,double q){std::sort(v.begin(),v.end());return v[(size_t)(q*(v.size()-1))];}
int bad=0;
void run(const char*name,double err0,double err1,double settle,int stand){
  std::vector<double> so,sn,po,pn,arr;int early=0,never=0,flips=0;const int N=1000;
  for(int t=0;t<N;t++){srand(t);LatLon car={422800000,-837400000};
    double en=gs(),ee=gs();PositionFilter pf;SpotFinder sf;sf.start();Arrival ar;bool saved=false;LatLon old{};bool oldSaved=false;double first=-1;int arrivals=0;
    for(int s=0;s<700;s++){
      // stands, walks 120 m away, waits, walks back, stays
      double x=0,v=0;if(s>stand){double k=s-stand;if(k<86){x=k*1.4;v=1.4;}else if(k<150)x=120;else if(k<236){x=120-(k-150)*1.4;v=-1.4;}else x=0;}
      double sig=err1+(err0-err1)*exp(-s/settle),a=exp(-1/60.);en=en*a+sqrt(1-a*a)*gs();ee=ee*a+sqrt(1-a*a)*gs();
      // hAcc is about the 1-sigma radius
      Fix f;f.pos=moved(car,{(float)(x+en*sig*.7+gs()*.3),(float)(ee*sig*.7+gs()*.3)});f.errorM=sig;f.hasSpeed=true;f.speed={(float)(v+gs()*.08),(float)(gs()*.08)};f.at=1000+s*1000;
      pf.add(f);sf.add(f);
      if(!oldSaved&&sig<=15){oldSaved=true;old=f.pos;so.push_back(distanceM(old,car));}
      if(!saved&&(sig<=SAVE_GOOD_ERROR_M||(s>12&&sig<=SAVE_MAX_ERROR_M)||s>45)){saved=true;ar.saved();}
      if(!saved)continue;
      LatLon me=moved(car,{(float)x,0});if(s>20){po.push_back(distanceM(f.pos,me));pn.push_back(distanceM(pf.pos(),me));}
      if(ar.update(f.at,distanceM(pf.pos(),sf.spot()),sig)){arrivals++;if(first<0)first=x;if(s<stand+150)early++;}
    }
    sn.push_back(distanceM(sf.spot(),car));if(first<0)never++;else arr.push_back(fabs(first));if(arrivals>1)flips++;
  }
  printf("%-22s car spot: before %4.1f m (1 in 10: %4.1f), now %4.1f (%4.1f) | position 1 in 10: %4.1f -> %4.1f | \"made it\" at %4.1f m (1 in 10: %4.1f), early %d, never %d, twice %d of %d\n",name,med(so,.5),med(so,.9),med(sn,.5),med(sn,.9),med(po,.9),med(pn,.9),arr.empty()?-1:med(arr,.5),arr.empty()?-1:med(arr,.9),early,never,flips,N);
  if(early>N/50)bad++;
}
int main(){run("good, open sky",3,1.5,10,20);run("GPS just switched on",14,3,20,5);run("between buildings",12,6,30,5);run("tap and go",10,3,25,1);
  // a real UBX message
  uint8_t p[92]={},o[110];p[20]=3;p[21]=1;auto put=[&](int k,int32_t v){for(int i=0;i<4;i++)p[k+i]=(uint32_t)v>>(8*i);};put(24,-837400000);put(28,422800000);put(40,2500);put(48,-1200);put(52,700);
  GpsParser g;int n=GpsParser::frame(o,1,7,p,92);for(int i=0;i<n;i++)g.feed(o[i],5000);
  bool ok=g.data.fix&&g.data.fixes==1&&g.data.hasSpeed&&fabs(g.data.speed.north+1.2)<1e-3&&fabs(g.data.speed.east-.7)<1e-3;puts(ok?"ok   speed from the GPS message":"FAIL speed");bad+=!ok;
  puts(bad?"FAILED":"all passed");return bad;}
