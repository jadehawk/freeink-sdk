#pragma once
#include <cstdint>
#include <vector>
#include <array>
#include <Arduino.h>
struct WireStub {
  std::array<uint8_t,8> expander{255,255,255,255,0,0,255,255};
  std::array<uint8_t,11> touch{};
  std::vector<std::vector<uint8_t>> writes;
  std::vector<uint8_t> tx,rx;
  uint8_t address=0,reg=0;
  unsigned offset=0;
  bool failExpander=false, failTouch=false;
  unsigned long expanderReadyAt=0;  // expander NACKs until millis() reaches this
  unsigned long pgFallsAt=0;  // optional delayed TPS power-good deassertion
  unsigned failInputReads=0;  // simulate transient input read failures
  bool pgFloatsHighInSleep=false;
  uint8_t tpsEnable=0, tpsPg=0;
  bool failTps=false, tpsEnableStuck=false;
  unsigned tpsClearWrites=0;
  bool started=false;
  int ends=0;
  bool begin(int,int,uint32_t) { started=true; return true; }
  bool end() { started=false; ++ends; return true; }
  bool expanderDown() const;
  void setTimeOut(int) {}
  void beginTransmission(uint8_t a) { address=a; tx.clear(); }
  void write(uint8_t v) { tx.push_back(v); }
  void write(const uint8_t* v,size_t n) { tx.insert(tx.end(),v,v+n); }
  int endTransmission(bool=true) {
    if ((address==0x20 && expanderDown()) || ((address==0x15 || address==0x38) && failTouch) ||
        (address==0x68 && (failTps || !(expander[2] & 4)))) return 1;
    if (!tx.empty()) reg=tx[0];
    if (address==0x20 && tx.size()>1) {
      writes.push_back(tx);
      for(size_t i=1;i<tx.size();++i) expander.at(reg+i-1)=tx[i];
    }
    if (address==0x68 && tx.size()==2 && reg==1 && tx[1]==0) {
      ++tpsClearWrites;
      if (!tpsEnableStuck) tpsEnable=0;
    }
    return 0;
  }
  int requestFrom(uint8_t a,uint8_t n,uint8_t) {
    rx.clear(); offset=0;
    if(a==0x20 && !expanderDown()) {
      if(reg==0 && failInputReads) { --failInputReads; return 0; }
      if(reg==0 && pgFallsAt && millis()>=pgFallsAt) {
        expander[0] &= ~(1u << 7);
        pgFallsAt=0;
      }
      for(unsigned i=0;i<n;++i) {
        uint8_t v=expander.at(reg+i);
        if(reg+i==0 && pgFloatsHighInSleep && !(expander[2]&4)) v |= 1u<<7;
        rx.push_back(v);
      }
    }
    if(a==0x68 && !failTps && (expander[2]&4) && n==1) {
      if(reg==1) rx.push_back(tpsEnable);
      if(reg==0x0f) rx.push_back(tpsPg);
    }
    if((a==0x15 || a==0x38) && !failTouch && reg==2) rx.assign(touch.begin(),touch.begin()+n);
    return rx.size();
  }
  int available() { return rx.size()-offset; }
  uint8_t read() { return rx.at(offset++); }
};
inline WireStub Wire;
inline bool WireStub::expanderDown() const { return failExpander || fakeNow < expanderReadyAt; }
