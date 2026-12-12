// SPDX-License-Identifier: Apache-2.0
#include "Scene.h"
#include <new>
#include <math.h>
#include <algorithm>
#include <string.h>

namespace demo {
static float clamp(float x,float a,float b) { return std::max(a,std::min(b,x)); }
static int sat(int n) { return n<0?0:n>255?255:n; }
static uint16_t rgb(int r,int g,int b) {
    return uint16_t((sat(r)>>3)<<11 | (sat(g)>>2)<<5 | (sat(b)>>3));
}

bool Scene::begin(int w,int h) {
    if (w<W*2/3 || w>2*W || h<H*2/3 || h>2*H) return false;
    pixels_.reset(new(std::nothrow) uint16_t[W*H]);
    if (!pixels_) return false;
    w_=w; h_=h; carry_=tick_=0; gx_=gy_=0; paused_=false; theme_=0;
    grid_.reset(new(std::nothrow) Cell[NX*NY]());
    work_.reset(new(std::nothrow) Cell[NX*NY]());
    if (!grid_ || !work_) return false;
    wind_=drift_=0; burst_=0;
    for (int i=0;i<112;i++) { ++tick_; step(); }
    draw();
    return true;
}
void Scene::tilt(float x,float y) {
    gx_=clamp(x*config::TiltGain,-1,1);
    gy_=clamp(y*config::TiltGain,-1,1);
}
void Scene::action() {
    if (paused_) return;
    burst_=24;
}
void Scene::update(uint32_t dt) {
    if (!paused_) {
        carry_+=std::min(dt,uint32_t(500));
        while (carry_>=25) { carry_-=25; tick_=(tick_+1)%120000; step(); }
    }
    draw();
}
// Semi-Lagrangian transport on a grid with three screen pixels per cell.
// Velocities are signed 8.8 fixed point, in cells per simulation step.
void Scene::inject(float x,float y,float radius,float vx,float vy,int dye) {
    for (int j=std::max(1,int(y-radius));j<NY-1 && j<=y+radius;j++)
        for (int i=std::max(1,int(x-radius));i<NX-1 && i<=x+radius;i++) {
            float f=1-((x-i)*(x-i)+(y-j)*(y-j))/(radius*radius);
            if (f<=0) continue;
            Cell& c=grid_[j*NX+i];
            auto& channel=dye?c.b:c.a;
            channel=uint8_t(sat(channel+int(145*f)));
            c.vx=int16_t(c.vx*(1-f)+vx*256*f);
            c.vy=int16_t(c.vy*(1-f)+vy*256*f);
        }
}
void Scene::vortex(float x,float y,float strength) {
    for (int j=1;j<NY-1;j++) for (int i=1;i<NX-1;i++) {
        float a=i-x,b=j-y;
        float f=strength*9/(20+a*a+b*b);
        Cell& c=grid_[j*NX+i];
        c.vx=int16_t(clamp(c.vx-b*f,-620,620));
        c.vy=int16_t(clamp(c.vy+a*f,-620,620));
    }
}
void Scene::step() {
    for (int k=0;k<NX*NY;k++) grid_[k].vx=grid_[k].vy=0;
    float t=tick_*.025f;
    wind_+=(gx_-wind_)*.08f;
    drift_+=(gy_-drift_)*.08f;
    // Two rising plumes curl away from the heated source.
    inject(20+3*sinf(t*2),74,3.8f,.3f*sinf(t*3),-1.42f,0);
    inject(25+3*cosf(t*2),75,3.2f,-.2f,-1.24f,1);
    vortex(21+10*sinf(t*2),57+6*cosf(t),148);
    vortex(23+11*cosf(t*1.6f),39+9*sinf(t),-151);
    vortex(18+10*cosf(t),19,110);
    if (burst_) {
        inject(22,65,8,0,-2.1f,1);
        vortex(14,58,-250); vortex(30,58,250);
    }
    // Smaller counter-rotating eddies roll up the edges of each sheet.
    for (int k=0;k<8;k++) {
        float a=t*(1+k*.06f)+k*5;
        vortex(NX*(.5f+.31f*cosf(a)),NY*(.5f+.32f*sinf(.75f*a+k)),k%2?109:-109);
    }
    vortex(21+7*cosf(t*2),49,-200);
    vortex(21+8*sinf(t*3),28,210);
    if (burst_) --burst_;
    for (int y=1;y<NY-1;y++) for (int x=1;x<NX-1;x++) {
        int k=y*NX+x;
        const Cell& c=grid_[k];
        int u=std::max(0,std::min((NX-1)*256-1,x*256-c.vx-int(wind_*155)));
        int v=std::max(0,std::min((NY-1)*256-1,y*256-c.vy-int(drift_*85)+205));
        int p=(v>>8)*NX+(u>>8),a=u&255,b=v&255;
        const auto* src=grid_.get()+p;
        auto sample=[=](int l,int r,int d,int e) {
            return ((l*(256-a)+r*a)*(256-b)+(d*(256-a)+e*a)*b+32768)>>16;
        };
        Cell& dest=work_[k];
        int da=sample(src->a,src[1].a,src[NX].a,src[NX+1].a);
        int db=sample(src->b,src[1].b,src[NX].b,src[NX+1].b);
        dest.a=uint8_t(da*252/256); dest.b=uint8_t(db*252/256);

    }
    grid_.swap(work_);
}
void Scene::draw() {
    int gamma[256];
    for (int i=0;i<256;i++) gamma[i]=int(sqrtf(i*255.f));
    for (int y=0;y<H;y++) for (int x=0;x<W;x++) {
        int i=std::min(NX-2,x/3),j=std::min(NY-2,y/3);
        int a=std::min(3,x-i*3),b=std::min(3,y-j*3);
        const auto* s=grid_.get()+j*NX+i;
        auto smooth=[=](int p,int q,int r,int t) {
            return ((p*(3-a)+q*a)*(3-b)+(r*(3-a)+t*a)*b)/9;
        };
        int u=smooth(s->a,s[1].a,s[NX].a,s[NX+1].a);
        int v=smooth(s->b,s[1].b,s[NX].b,s[NX+1].b);
        u=gamma[u]; v=gamma[v];
        int light=std::max(0,int(s->a)+s->b-s[NX].a-s[NX].b)/2;
        int l=(u+v)/2+light;
        int r=12+l*3/4+v/3,g=9+l+u/5,blue=23+l+u/2+v/3;
        if (theme_==1) { r=10+l+v; g=6+l*2/3; blue=16+l/2; }
        if (theme_==2) { r=6+l/3; g=14+l+v/3; blue=19+l+u/2; }
        int base=std::max(0,100-abs(x-67)*3-abs(y-227)*5);
        pixels_[y*W+x]=rgb(r+base,g+base,blue+base);
    }
}
void Scene::composeRows(int y,int count,uint16_t* out,bool swap) const {
    if (!out || y<0 || y>=h_ || count<1 || count>h_-y) return;
    for (int j=y;j<y+count;j++) {
        const auto* row=pixels_.get()+(j*H/h_)*W;
        for (int i=0;i<w_;i++) {
            uint16_t c=row[i*W/w_];
            *out++=swap?uint16_t((c<<8)|(c>>8)):c;
        }
    }
}
}
