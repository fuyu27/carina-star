// Renders the real screens as an animation: anim OUT.rgb  (25 fps)
#include <initializer_list>
#include <cstdio>
#include <cstdlib>
#include "../CarinaStar/screens.h"
static Canvas cv; FILE*o; static uint32_t T=5000;
void frame(View&v){v.now=T;T+=40;drawScreen(cv,v);uint8_t b[3*240];for(int y=0;y<240;y++){for(int x=0;x<240;x++){uint16_t p=cv.px[y*240+x];b[x*3]=(p>>11)*255/31;b[x*3+1]=((p>>5)&63)*255/63;b[x*3+2]=(p&31)*255/31;}fwrite(b,1,720,o);}}
int main(int c,char**a){(void)c;o=fopen(a[1],"wb");View v;auto go=[&](Screen s){v.screen=s;v.since=T;};auto run=[&](float s){for(int i=0;i<s*25;i++)frame(v);};
 v.gpsTalking=v.gpsFix=true;v.heading=-35;
 go(Screen::Hello);run(2.4);v.home=Home::NoCar;go(Screen::Home);run(2.6);
 v.top="car saved";v.bottom="have fun";v.mood=Mood::Love;go(Screen::Message);run(2.6);
 v.home=Home::Guide;go(Screen::Home);v.meters=210;v.carBearing=0;
 for(int i=0;i<110;i++){float u=i/110.f;u=u*u*(3-2*u);v.heading=-105+105*u+3*sinf(i*.2f);v.aimed=fabsf(wrap180(v.heading))<AIMED_DEG;frame(v);}
 for(int i=0;i<110;i++){v.heading=6*sinf(i*.11f);v.aimed=true;v.meters=210-i*1.85f;frame(v);}
 v.home=Home::Arrived;v.since=T;run(3.2);
 if(c>2){ // extra screens
  v.heading=20;v.home=Home::Guide;v.aimed=false;v.stale=true;v.meters=290;go(Screen::Home);run(2);v.stale=false;
  v.home=Home::Saving;v.gpsFix=false;go(Screen::Home);run(2);v.home=Home::NoCompass;go(Screen::Home);run(2);go(Screen::ConfirmSave);run(2);go(Screen::Menu);run(2);go(Screen::Intro);run(2);
  v.progress=.62;go(Screen::Calibrate);run(2);go(Screen::LayFlat);run(2);v.top="try again";v.bottom="away from metal";v.mood=Mood::Sad;go(Screen::Message);run(2);
  v.top="good night";v.bottom="touch to wake";v.mood=Mood::Sleepy;go(Screen::Message);run(2.4);
  v.home=Home::Guide;v.meters=1930;v.carBearing=200;v.batteryV=3.5;go(Screen::Home);run(1);v.meters=303;v.carBearing=-80;v.interference=true;run(1);}
 if(c>2){v.interference=false;v.batteryV=4;v.canUndo=true;go(Screen::ConfirmSave);run(2);
  const char*m[5][2]={{"car unit found","saves by itself"},{"car spot saved","all by itself"},{"car spot saved","may be a bit off"},{"no GPS here","tap at the car"},{"last spot","is back"}};Mood q[5]={Mood::Joy,Mood::Love,Mood::Love,Mood::Sad,Mood::Happy};
  for(int i=0;i<5;i++){v.top=m[i][0];v.bottom=m[i][1];v.mood=q[i];go(Screen::Message);run(2);}}
 if(c>2)for(float b:{4.17f,3.88f,3.75f,3.62f,0.3f}){/*BATT*/v.canUndo=false;v.batteryV=b;go(Screen::Menu);run(2);}
 v.canUndo=false;go(Screen::ConfirmSave);run(2);
 if(c>2){v.batteryV=4;go(Screen::LayFlat);run(2);go(Screen::StandUp);run(2);for(Home h:{Home::Parked,Home::Riding,Home::Parking,Home::Arrived}){v.home=h;go(Screen::Home);run(2);}v.batteryV=3.9;go(Screen::Menu);run(2);}
 fclose(o);}
