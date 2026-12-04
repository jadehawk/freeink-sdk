#!/usr/bin/env python3
"""Exercise the production sleep cleanup with recording panel stubs."""
from pathlib import Path
import subprocess
import tempfile
s=(Path(__file__).resolve().parents[2]/"src/driver/EpdiyDriver.cpp").read_text()
a=s.index("void EpdiyDriver::deepSleep(")
b=s.index("void EpdiyDriver::display(",a)
code=r"""
#include <cassert>
#include <cstdio>
#include <string>
static bool g_started=true,g_glassMatchesFront=true,g_deepInk=false,drawOk=true;
static int g_powerLock;
static constexpr int portMAX_DELAY=0;
static std::string calls;
enum class Draw {Gc16All};
static void drawFront(Draw how){
 assert(how==Draw::Gc16All);calls+='D';g_glassMatchesFront=drawOk;
 if(drawOk)g_deepInk=true;
}
static void xSemaphoreTake(int,int){calls+='L';}
static void xSemaphoreGive(int){calls+='U';}
static void powerOffLocked(){calls+='P';}
struct EpdBus {};
struct EpdiyDriver {void deepSleep(EpdBus&);};
"""+s[a:b]+r"""
int main(){
 EpdBus bus; EpdiyDriver driver;
 driver.deepSleep(bus);assert(calls=="DLPU" && g_glassMatchesFront && g_deepInk);
 calls.clear();g_deepInk=false;g_started=false;driver.deepSleep(bus);assert(calls.empty());
 calls.clear();g_started=true;g_glassMatchesFront=false;driver.deepSleep(bus);assert(calls=="LPU");
 calls.clear();g_glassMatchesFront=true;drawOk=false;driver.deepSleep(bus);
 assert(calls=="DLPU" && !g_glassMatchesFront);
 calls.clear();g_deepInk=true;g_glassMatchesFront=true;drawOk=true;driver.deepSleep(bus);
 assert(calls=="LPU");
 puts("Sleep redraw policy and locked power-off passed");
}
"""
with tempfile.TemporaryDirectory(prefix="epdiy-sleep-") as tmp:
 p=Path(tmp);(p/"test.cpp").write_text(code)
 subprocess.run(["c++","-std=c++17","-Wall","-Wextra","-Werror","-fsanitize=address,undefined",str(p/"test.cpp"),"-o",str(p/"test")],check=True)
 subprocess.run([str(p/"test")],check=True)
