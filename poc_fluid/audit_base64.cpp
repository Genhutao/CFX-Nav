#include "fluid_base64.h"
#include <cstdio>
#include <random>
#include <vector>

int main() {
  std::mt19937 rng(319337);
  const char* alphabet="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  for (unsigned trial=0;trial<4100;++trial) {
    unsigned n=trial<4096 ? trial : 1040000+(trial&3);
    std::vector<uint8_t> bytes(n);
    for (auto& b:bytes) b=uint8_t(rng());
    std::string expected(trial%32,'!'), actual=expected;
    append64(actual,bytes.data(),n);
    uint32_t buffer=0;
    unsigned bits=0;
    for (auto b:bytes) {
      buffer=buffer*256u+b; bits+=8;
      while (bits>=6) { bits-=6; expected+=alphabet[(buffer>>bits)&63]; }
    }
    if (bits) expected+=alphabet[(buffer<<(6-bits))&63];
    expected.append((3-n%3)%3,'=');
    if (expected!=actual) { std::fprintf(stderr,"Mismatch at size %u\n",n); return 1; }
  }
  std::puts("PASS SSE Base64 4100 lengths, unaligned offsets and padding");
}
