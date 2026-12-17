#!/usr/bin/env python3
"""Check production EPDiy refresh selection without panel hardware."""
from pathlib import Path
import subprocess
import tempfile
root=Path(__file__).resolve().parents[2]
source=(root/'src/driver/EpdiyDriver.cpp').read_text()
a=source.index('void EpdiyDriver::display(')
b=source.index('void EpdiyDriver::copyGrayscaleLsb(',a)
tone=source[source.index('constexpr uint8_t kInkLevel'):source.index('// How a frame reaches the glass.')]
g=source.index('bool EpdiyDriver::displayGray16Image(')
gray=source[g:source.index('PanelDriver& epdiyDriver()',g)]
code=r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
struct EpdBus {};
enum class RefreshMode {Full,Half,Fast};
enum class Draw {Gc16Reinforced,Gc16All,Gc16Clean,Tuned,TunedClean,TunedCleanFromFront};
static bool g_started=true,g_basePending,g_resyncPending,g_firstFrameAllPixels,g_glassMatchesFront=true;
static unsigned changed,calls;
static Draw last;
static uint32_t expandFrame(const uint8_t*) {return changed;}
static bool drawOk=true;
static void drawFront(Draw how);
struct Geometry {uint32_t bufferSize;};
static uint8_t frontFb[8];
static int g_hl;
static uint8_t* epd_hl_get_framebuffer(void*) {return frontFb;}
struct EpdiyDriver {
 Geometry geometry() const {return {2};}
 void display(EpdBus&,const uint8_t*,const uint8_t*,RefreshMode,bool);
 bool displayGray16Image(EpdBus&,const uint8_t*,bool,bool);
};
'''+tone+r'''
static void drawFront(Draw how) {
 calls++;last=how;g_glassMatchesFront=drawOk;
 if(drawOk){g_firstFrameAllPixels=false;g_deepInk=how==Draw::Gc16All||how==Draw::Gc16Clean;g_builtinInk=g_deepInk||how==Draw::Gc16Reinforced;}
}
'''+source[a:b]+gray+r'''
int main() {
 EpdBus bus; EpdiyDriver driver; uint8_t fb=0;
 auto run=[&](RefreshMode mode) {calls=0;driver.display(bus,&fb,nullptr,mode,false);};
 for(unsigned n : {1u,100000u}) {changed=n;run(RefreshMode::Fast);assert(calls==1 && last==Draw::Gc16Reinforced);}
 changed=0;run(RefreshMode::Fast);assert(calls==0);
 g_glassMatchesFront=false;run(RefreshMode::Fast);assert(calls==1 && last==Draw::Gc16Reinforced);
 g_glassMatchesFront=true;
 run(RefreshMode::Half);assert(calls==1 && last==Draw::Gc16All);
 run(RefreshMode::Full);assert(calls==1 && last==Draw::Gc16All);
 g_firstFrameAllPixels=true;drawOk=false;run(RefreshMode::Fast);assert(calls==1 && last==Draw::Gc16Clean && g_firstFrameAllPixels);
 drawOk=true;run(RefreshMode::Fast);assert(calls==1 && last==Draw::Gc16Clean && !g_firstFrameAllPixels);
 g_resyncPending=true;run(RefreshMode::Fast);assert(calls==1 && last==Draw::Gc16All && !g_resyncPending);
 g_basePending=true;changed=1;run(RefreshMode::Fast);assert(!g_basePending);
 g_started=false;run(RefreshMode::Fast);assert(calls==0);
 uint8_t image[8]={0xB1,0xF0};  // ink 11,1 then 15,0; the rest white
 assert(!driver.displayGray16Image(bus,image,true,false) && calls==0);
 g_started=true;g_glassMatchesFront=true;
 // 16-level image: mapped into the front buffer, left pixel to the low nibble.
 g_basePending=true;calls=0;
 assert(driver.displayGray16Image(bus,image,true,false) && calls==1 && last==Draw::Gc16All && !g_basePending);
 assert(frontFb[0]==0xD4 && frontFb[1]==0xF0 && frontFb[2]==0xFF);
 assert(!driver.displayGray16Image(bus,nullptr,true,false) && calls==1);
 // fast: changed pixels only, and nothing at all for the image already up.
 calls=0;assert(driver.displayGray16Image(bus,image,true,true) && calls==0);
 image[3]=0x08;assert(driver.displayGray16Image(bus,image,true,true) && calls==1 && last==Draw::Gc16Reinforced);
 assert(frontFb[3]==0x6F);
 g_glassMatchesFront=false;calls=0;assert(driver.displayGray16Image(bus,image,true,true) && calls==1);
 g_resyncPending=true;assert(driver.displayGray16Image(bus,image,true,true) && last==Draw::Gc16All && !g_resyncPending);
 drawOk=false;assert(!driver.displayGray16Image(bus,image,true,false));drawOk=true;
 // Calibration table in use: ink i is level 15 - i, fast is the tuned draw and
 // a clean frame is drawn from a cleared screen.
 g_tuned=true;g_builtinInk=false;uint8_t direct[8]={0xB1,0xF0};
 calls=0;assert(driver.displayGray16Image(bus,direct,true,true) && calls==1 && last==Draw::Tuned);
 assert(frontFb[0]==0xE4 && frontFb[1]==0xF0 && frontFb[2]==0xFF);
 assert(driver.displayGray16Image(bus,direct,true,false) && last==Draw::TunedClean);
 g_resyncPending=true;assert(driver.displayGray16Image(bus,direct,true,true) && last==Draw::Gc16All && !g_resyncPending);
 // Deep ink from an every-pixel built-in frame: the next image starts from a clear, even if unchanged.
 g_builtinInk=true;calls=0;assert(driver.displayGray16Image(bus,direct,true,true) && calls==1 && last==Draw::TunedCleanFromFront);
 g_builtinInk=true;g_glassMatchesFront=false;calls=0;assert(driver.displayGray16Image(bus,direct,true,true) && calls==1 && last==Draw::TunedClean);
 g_deepInk=false;calls=0;assert(driver.displayGray16Image(bus,direct,true,true) && calls==0);
 g_tuned=false;
 puts("EPDiy refresh policy: small/large changes, no-op, invalid baseline, cleanup, startup and 16-level image passed");
}
'''
code='#include <initializer_list>\n'+code
with tempfile.TemporaryDirectory(prefix='epdiy-policy-') as tmp:
 p=Path(tmp);(p/'test.cpp').write_text(code)
 subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)

# Exercise the actual white pass, including allocation and draw failures.
white=source[source.index('EpdDrawError whitePass('):source.index('void drawFront(Draw how)')]
white_code=r"""
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <cstring>
enum EpdDrawError { EPD_DRAW_SUCCESS, EPD_DRAW_FAILED_ALLOC, EPD_DRAW_FAILED };
using EpdWaveform=int;
static EpdWaveform MY_WAVEFORM=0, tuned=1;
static const EpdWaveform* selected=&tuned;
static constexpr int MODE_GC16=0, MALLOC_CAP_SPIRAM=0;
static uint8_t pixels[]={0x12,0x34,0x56,0x78};
static struct {uint8_t* front_fb;} g_hl{pixels};
static bool allocFail=false, drawFail=false;
static int draws=0, frees=0;
static int epd_width(){return 4;}
static int epd_height(){return 2;}
static void* heap_caps_malloc(size_t size,int){return allocFail?nullptr:malloc(size);}
static void heap_caps_free(void* p){++frees;free(p);}
static void epd_hl_waveform(void*,const EpdWaveform* wave){selected=wave;}
static EpdDrawError epd_hl_update_screen_from_white(void*,int,int){
  ++draws;assert(selected==&MY_WAVEFORM);
  for(auto px:pixels)assert(px==0xFF);
  return drawFail?EPD_DRAW_FAILED:EPD_DRAW_SUCCESS;
}
"""+white+r"""
int main(){
  const uint8_t expected[]={0x12,0x34,0x56,0x78};
  allocFail=true;
  assert(whitePass(&tuned,25)==EPD_DRAW_FAILED_ALLOC && draws==0 && frees==0);
  assert(memcmp(pixels,expected,4)==0 && selected==&tuned);
  allocFail=false;drawFail=true;
  assert(whitePass(&tuned,25)==EPD_DRAW_FAILED && draws==1 && frees==1);
  assert(memcmp(pixels,expected,4)==0 && selected==&tuned);
  drawFail=false;
  assert(whitePass(&tuned,25)==EPD_DRAW_SUCCESS && draws==2 && frees==2);
  assert(memcmp(pixels,expected,4)==0 && selected==&tuned);
}
"""
with tempfile.TemporaryDirectory(prefix='epdiy-white-') as tmp:
 p=Path(tmp);(p/'test.cpp').write_text(white_code)
 subprocess.run(['c++','-std=c++17','-Wall','-Wextra','-Werror',str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
 print('White pass: allocation failure, drawing failure and frame restoration passed')
