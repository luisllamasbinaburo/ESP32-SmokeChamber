// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <stdint.h>
#include <memory>
#include "Config.h"
namespace demo {
class Scene {
public:
    bool begin(int width,int height);
    void update(uint32_t dt);
    void action();
    void tilt(float x,float y);
    void togglePause() { paused_=!paused_; }
    void nextTheme() { theme_=(theme_+1)%3; }
    int width() const { return w_; }
    int height() const { return h_; }
    size_t memoryBytes() const { return sizeof(*this)+W*H*2+2*NX*NY*sizeof(Cell); }
    void composeRows(int y,int count,uint16_t* out,bool swap=false) const;

private:
    static constexpr int W=135,H=240;
    int w_=0,h_=0,theme_=0;
    float gx_=0,gy_=0;
    uint32_t carry_=0,tick_=0;
    bool paused_=false;
    std::unique_ptr<uint16_t[]> pixels_;
    void step();
    void draw();
    static constexpr int NX=W/3,NY=H/3;
    struct Cell { int16_t vx,vy; uint8_t a,b; };
    std::unique_ptr<Cell[]> grid_,work_;
    uint8_t burst_=0;
    float wind_=0,drift_=0;
    void inject(float x,float y,float radius,float vx,float vy,int dye);
    void vortex(float x,float y,float strength);
};
}
