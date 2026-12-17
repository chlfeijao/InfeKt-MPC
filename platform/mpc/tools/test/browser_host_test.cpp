// SPDX-License-Identifier: GPL-3.0-only
// Build: g++ -std=c++17 -I third_party/mpc-plugin-sdk/framework platform/mpc/tools/test/browser_host_test.cpp -o /tmp/bht -ldl -lpthread
// Run:   /tmp/bht platform/mpc/InfeKt/build/native/infekted-ti.so   (expects /media/MPC-SSD/Virus/Banks/*.syx)
// Hardware-like host: audio on its own thread, UI changes from another thread, and the host
// echoes every automate notification back as a setParameter (as a host updating its model might).
#include "mpc_vst2_abi.h"
#include <dlfcn.h>
#include <cstdio>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>
AEffect* e; std::mutex m; std::vector<std::pair<int,float>> echo; std::atomic<bool> stop{false};
VstIntPtr host(AEffect*, VstInt32 op, VstInt32 i, VstIntPtr, void*, float v){ if(op==0){ std::lock_guard<std::mutex> g(m); echo.push_back({i,v}); } if(op==1) return 2400; return 0; }
std::string disp(int i){ char b[256]={0}; e->dispatcher(e,effGetParamDisplay,i,0,b,0); return b; }
void ms(int n){ std::this_thread::sleep_for(std::chrono::milliseconds(n)); }
void ui(int i,float v){ e->setParameter(e,i,v); ms(60); }
bool en=false; void push(){ en=!en; ui(198,en?1.f:0.f); }
void show(const char* t){ printf("--- %s  [%s]  status: %s\n", t, disp(218).c_str(), disp(219).c_str());
  int hi=(int)(e->getParameter(e,201)*8+0.5); for(int r=0;r<8;r++){ std::string s=disp(202+r); if(s.empty()) continue; printf("  %c %s\n", r==hi?'>':' ', s.c_str()); } }
int main(int,char**argv){
  void* h=dlopen(argv[1],RTLD_NOW); e=((AEffect*(*)(audioMasterCallback))dlsym(h,"VSTPluginMain"))(host);
  e->dispatcher(e,effOpen,0,0,0,0); e->dispatcher(e,effSetSampleRate,0,0,0,44100); e->dispatcher(e,effSetBlockSize,0,128,0,0); e->dispatcher(e,effMainsChanged,0,1,0,0);
  std::thread audio([]{ static float L[128],R[128]; float* o[2]={L,R}; while(!stop){ e->processReplacing(e,nullptr,o,128); ms(3);} });
  std::thread echoer([]{ while(!stop){ std::vector<std::pair<int,float>> v; { std::lock_guard<std::mutex> g(m); v.swap(echo);} for(auto&p:v) e->setParameter(e,p.first,p.second); ms(20);} });
  ms(300); show("start (UI thread != audio thread, host echoes)");
  ui(194,1/511.f); show("wheel +1");
  push(); show("push");
  ui(194,2/511.f); push(); show("wheel +1, push");
  ui(194,1/511.f); push(); show("wheel -1, push");
  push(); show("push (open .syx)");
  for(int k=2;k<=12;k++) ui(194,k/511.f); show("wheel x11");
  ui(195,5/63.f); show("PAGE pot -> 6");
  ui(196,8/26.f); show("A-Z pot -> H");
  push(); ms(100); printf("LOADED: %s\n", disp(192).c_str());
  ui(221,1.f); ms(300); printf("FAV: %s\n", disp(222).c_str());
  ui(221,0.f); ms(300); printf("FAV again: %s\n", disp(222).c_str());
  ui(10,0.3f); ms(100); ui(221,1.f); ms(300); printf("FAV after an edit: %s\n", disp(222).c_str());
  ui(220,1.f); ms(300); show("IMPORT (bank open)");
  ui(220,0.f); ms(300); show("IMPORT again (same bank)");
  ui(199,1.f); show("BACK");
  ui(197,0); show("DRIVE pot -> 1");
  push(); show("push (open USER BANKS)");
  push(); show("push (open the imported bank)");
  ui(199,1.f); ui(199,0.f); show("BACK x2 (root)");
  ui(194,0); show("wheel to top");
  push(); show("push (open FAVORITES)");
  ui(194,2/511.f); push(); ms(100); printf("LOADED: %s\n", disp(192).c_str());
  ui(194,3/511.f); push(); ms(100); printf("empty position, still: %s\n", disp(192).c_str());
  stop=true; audio.join(); echoer.join();
  e->dispatcher(e,effMainsChanged,0,0,0,0); e->dispatcher(e,effClose,0,0,0,0); printf("closed\n");
}
