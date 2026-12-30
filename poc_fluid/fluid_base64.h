#pragma once
#include <cstdint>
#include <string>
#if defined(__AVX2__)
#include <immintrin.h>
#endif

// Destination holds exactly 4*ceil(n/3) bytes, with standard padding.
static void write64(char* p,const void* data,size_t n) {
  static constexpr char t[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const auto* d = static_cast<const uint8_t*>(data);
  size_t i = 0;
#if defined(__AVX2__)
  // Each 128-bit lane maps four triples (a,b,c) to words a:b and b:c.
  // Shift the selected 6-bit fields into their separate output bytes.
  const auto order = _mm256_broadcastsi128_si256(_mm_setr_epi8(
      1,0,2,1, 4,3,5,4, 7,6,8,7, 10,9,11,10));
  const auto adjust = _mm256_broadcastsi128_si256(_mm_setr_epi8(
      65,71, -4,-4,-4,-4,-4,-4,-4,-4,-4,-4, -19,-16,0,0));
  // Two unaligned 16-byte loads cover exactly [i, i+28). Leave the
  // last 0..27 bytes to the scalar tail, including all padding.
  for (; i+28<=n; i+=24,p+=32) {
    auto bytes=_mm256_set_m128i(
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(d+i+12)),
      _mm_loadu_si128(reinterpret_cast<const __m128i*>(d+i)));
    auto words=_mm256_shuffle_epi8(bytes,order);
    auto lo=_mm256_mulhi_epu16(_mm256_and_si256(words,_mm256_set1_epi32(0x0fc0fc00)),
                               _mm256_set1_epi32(0x04000040));
    auto hi=_mm256_mullo_epi16(_mm256_and_si256(words,_mm256_set1_epi32(0x003f03f0)),
                               _mm256_set1_epi32(0x01000010));
    auto keys=_mm256_or_si256(lo,hi);
    auto ranges=_mm256_sub_epi8(_mm256_subs_epu8(keys,_mm256_set1_epi8(51)),
                                _mm256_cmpgt_epi8(keys,_mm256_set1_epi8(25)));
    auto ascii=_mm256_add_epi8(keys,_mm256_shuffle_epi8(adjust,ranges));
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(p),ascii);
  }
#endif
  for (; i+3<=n; i+=3) {
    const unsigned v=(d[i]<<16) | (d[i+1]<<8) | d[i+2];
    *p++=t[v>>18]; *p++=t[(v>>12)&63]; *p++=t[(v>>6)&63]; *p++=t[v&63];
  }
  if (i<n) {
    const unsigned v=(d[i]<<16) | (i+1<n ? d[i+1]<<8 : 0);
    *p++=t[v>>18]; *p++=t[(v>>12)&63]; *p++=i+1<n ? t[(v>>6)&63] : '='; *p='=';
  }
}

static void append64(std::string& out,const void* data,size_t n) {
  const size_t start=out.size();
  out.resize(start+(n+2)/3*4);
  write64(out.data()+start,data,n);
}
