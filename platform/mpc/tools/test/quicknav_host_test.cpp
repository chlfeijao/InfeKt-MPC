// SPDX-License-Identifier: GPL-3.0-only
// Build: g++ -std=c++17 -I third_party/mpc-plugin-sdk/framework platform/mpc/tools/test/quicknav_host_test.cpp -o /tmp/qht -ldl -lpthread
// Run:   /tmp/qht platform/mpc/InfeKt/build/native/infekted-ti.so
// The header's BANK / PATCH keys and the saved banks in the program list, the way the MPC drives them.
#include "mpc_vst2_abi.h"
#include <dlfcn.h>
#include <cstdio>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>
enum { BANK_DN = 273, BANK_UP, PATCH_DN, PATCH_UP, QTEXT, NPARAMS = 278 };
AEffect* e; std::mutex m; std::vector<std::pair<int,float>> echo; std::atomic<bool> stop{false};
VstIntPtr host(AEffect*, VstInt32 op, VstInt32 i, VstIntPtr, void*, float v){ if(op==0){ std::lock_guard<std::mutex> g(m); echo.push_back({i,v}); } if(op==1) return 2400; return 0; }
std::string disp(int i){ char b[256]={0}; e->dispatcher(e,effGetParamDisplay,i,0,b,0); return b; }
void ms(int n){ std::this_thread::sleep_for(std::chrono::milliseconds(n)); }
float tog[NPARAMS];
void press(int p){ tog[p]=tog[p]>0.5f?0.f:1.f; e->setParameter(e,p,tog[p]); ms(150); printf("  %-8s -> [%s]  %s\n", p==BANK_DN?"BANK -":p==BANK_UP?"BANK +":p==PATCH_DN?"PATCH -":"PATCH +", disp(QTEXT).c_str(), disp(192).c_str()); }
int main(int,char**argv){
  void* h=dlopen(argv[1],RTLD_NOW); e=((AEffect*(*)(audioMasterCallback))dlsym(h,"VSTPluginMain"))(host);
  if(e->numParams!=NPARAMS){ printf("params %d != %d\n", e->numParams, NPARAMS); return 1; }
  printf("programs: %d (256 factory + saved banks)\n", e->numPrograms);
  for(int p=256;p<e->numPrograms && p<262;p++){ char n[32]={0}; e->dispatcher(e,effGetProgramNameIndexed,p,0,n,0); printf("  program %d: %s\n", p, n); }
  e->dispatcher(e,effOpen,0,0,0,0); e->dispatcher(e,effSetSampleRate,0,0,0,44100); e->dispatcher(e,effSetBlockSize,0,128,0,0); e->dispatcher(e,effMainsChanged,0,1,0,0);
  std::thread audio([]{ static float L[128],R[128]; float* o[2]={L,R}; while(!stop){ e->processReplacing(e,nullptr,o,128); ms(3);} });
  std::thread echoer([]{ while(!stop){ std::vector<std::pair<int,float>> v; { std::lock_guard<std::mutex> g(m); v.swap(echo);} for(auto&p:v) e->setParameter(e,p.first,p.second); ms(20);} });
  ms(300);
  press(PATCH_UP); press(PATCH_UP); press(PATCH_UP); press(PATCH_DN);
  press(BANK_UP); press(PATCH_UP); press(BANK_UP); press(BANK_UP); press(BANK_DN); press(PATCH_DN);
  if(e->numPrograms>256){ e->dispatcher(e,effSetProgram,0,257,0,0); ms(100); printf("program 257 -> %s\n", disp(192).c_str()); }
  stop=true; audio.join(); echoer.join();
  e->dispatcher(e,effMainsChanged,0,0,0,0); e->dispatcher(e,effClose,0,0,0,0); printf("closed\n");
}
