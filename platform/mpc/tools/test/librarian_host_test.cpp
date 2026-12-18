// SPDX-License-Identifier: GPL-3.0-only
// Build: g++ -std=c++17 -I third_party/mpc-plugin-sdk/framework platform/mpc/tools/test/librarian_host_test.cpp -o /tmp/lht -ldl -lpthread
// Run:   /tmp/lht platform/mpc/InfeKt/build/native/infekted-ti.so   (expects /media/MPC-SSD/Virus/Banks/TrancePads.syx)
// Drives the LIBRARIAN page the way the MPC does (UI thread != audio thread, host echoes every change).
#include "mpc_vst2_abi.h"
#include <dlfcn.h>
#include <cstdio>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>
enum { L_CUR = 223, L_PAGE, R_CUR, R_PAGE, L_OPEN, R_OPEN, COPY, MOVE, SWAP, DEL, RENAME, UNDO, NEWB,
       L_HI = 236, L_ROW = 237, L_PATH = 253, R_HI = 254, R_ROW = 255, R_PATH = 271, STATUS = 272, NPARAMS = 278 };
AEffect* e; std::mutex m; std::vector<std::pair<int,float>> echo; std::atomic<bool> stop{false};
VstIntPtr host(AEffect*, VstInt32 op, VstInt32 i, VstIntPtr, void*, float v){ if(op==0){ std::lock_guard<std::mutex> g(m); echo.push_back({i,v}); } if(op==1) return 2400; return 0; }
std::string disp(int i){ char b[256]={0}; e->dispatcher(e,effGetParamDisplay,i,0,b,0); return b; }
void ms(int n){ std::this_thread::sleep_for(std::chrono::milliseconds(n)); }
void ui(int i,float v){ e->setParameter(e,i,v); ms(60); }
float tog[NPARAMS];
void press(int p){ tog[p]=tog[p]>0.5f?0.f:1.f; ui(p,tog[p]); ms(60); }
int hi(int p){ return (int)(e->getParameter(e,p)*8+0.5); }
std::string sel(int side){ int h=hi(side?R_HI:L_HI); return h<8?disp((side?R_ROW:L_ROW)+h):std::string("?"); }
void cur(int side,int i){ ui(side?R_CUR:L_CUR,i/511.f); }
bool go(int side,const std::string& name){ for(int i=0;i<140;i++){ cur(side,i); if(sel(side).find(name)!=std::string::npos) return true; } printf("!! not found: %s\n",name.c_str()); return false; }
void show(const char* t){
  printf("--- %s\n    status: %s\n", t, disp(STATUS).c_str());
  printf("    %-34s| %s\n", ("["+disp(L_PATH)+"]").c_str(), ("["+disp(R_PATH)+"]").c_str());
  int lh=hi(L_HI), rh=hi(R_HI);
  for(int r=0;r<8;r++){ std::string a=disp(L_ROW+r), b=disp(R_ROW+r); if(a.empty()&&b.empty()) continue;
    printf("  %c %-32s|%c %s\n", r==lh?'>':' ', a.c_str(), r==rh?'>':' ', b.c_str()); } }
int main(int,char**argv){
  void* h=dlopen(argv[1],RTLD_NOW); e=((AEffect*(*)(audioMasterCallback))dlsym(h,"VSTPluginMain"))(host);
  if(e->numParams!=NPARAMS){ printf("params %d != %d\n", e->numParams, NPARAMS); return 1; }
  e->dispatcher(e,effOpen,0,0,0,0); e->dispatcher(e,effSetSampleRate,0,0,0,44100); e->dispatcher(e,effSetBlockSize,0,128,0,0); e->dispatcher(e,effMainsChanged,0,1,0,0);
  std::thread audio([]{ static float L[128],R[128]; float* o[2]={L,R}; while(!stop){ e->processReplacing(e,nullptr,o,128); ms(3);} });
  std::thread echoer([]{ while(!stop){ std::vector<std::pair<int,float>> v; { std::lock_guard<std::mutex> g(m); v.swap(echo);} for(auto&p:v) e->setParameter(e,p.first,p.second); ms(20);} });
  ms(300); show("start");
  go(0,"MPC-SSD"); press(L_OPEN); go(0,"Virus"); press(L_OPEN); go(0,"Banks"); press(L_OPEN); go(0,"TrancePads"); press(L_OPEN);
  show("left: TrancePads.syx open");
  press(NEWB); show("NEW BANK");
  go(0,"HouseTip"); press(COPY); show("COPY HouseTip");
  go(0,"Razorblade"); press(COPY); go(0,"Midnight"); press(COPY); show("COPY Razorblade, Midnight");
  cur(1,1); press(SWAP); cur(1,3); press(SWAP); show("SWAP 001 <> 003");
  cur(1,1); press(RENAME); show("RENAME patch 001");
  ui(R_CUR,258/511.f); ui(R_CUR,256/511.f); press(R_OPEN); show("wheel +2 (letter), push");
  press(RENAME); show("RENAME (save)");
  cur(1,0); press(RENAME); ui(R_CUR,257/511.f); ui(R_CUR,256/511.f); press(RENAME); show("RENAME bank (first letter +1)");
  cur(1,2); press(DEL); show("DELETE 002");
  press(UNDO); show("UNDO");
  for(int k=0;k<4;k++){ go(0,".."); press(L_OPEN); printf("  up -> [%s] sel %s\n", disp(L_PATH).c_str(), sel(0).c_str()); }
  go(0,"FAVORITES"); press(L_OPEN);
  cur(0,1); cur(1,5); press(MOVE); show("MOVE favorite 001 -> target 005");
  press(UNDO); show("UNDO (both files back)");
  cur(1,3); printf("R sel: %s\n", sel(1).c_str()); press(R_OPEN); ms(300); printf("LISTEN: %s\n", disp(192).c_str()); show("after listen");
  cur(1,0); press(R_OPEN); show("right: back to LIBRARY");
  go(1,"NEW BANK"); press(DEL); show("DELETE bank (to TRASH)");
  press(UNDO); show("UNDO (bank back)");
  stop=true; audio.join(); echoer.join();
  e->dispatcher(e,effMainsChanged,0,0,0,0); e->dispatcher(e,effClose,0,0,0,0); printf("closed\n");
}
