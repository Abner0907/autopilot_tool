/*
 * Minimal stand-in for LCM's <lcm/lcm_coretypes.h>.
 *
 * SymForce's generated `sym::` runtime includes `lcmtypes/sym/type_t.hpp`, which is
 * produced by lcm-gen and therefore pulls in LCM's core serialization helpers.  The
 * hybrid_vio estimator only ever uses `type_t` as a compile-time tag
 * (`StorageOps<T>::TypeEnum()`); it never encodes or decodes an LCM message, and the node
 * speaks Cyclone DDS / Iceoryx rather than LCM.
 *
 * Rather than take a whole liblcm dependency for one enum, this header supplies exactly
 * the primitives `type_t.hpp` names, implemented to the real LCM wire format (network byte
 * order, no padding) so that anything which *does* call them behaves correctly.
 *
 * CMake prefers the system header when `liblcm-dev` is installed; this file is only added
 * to the include path when it is not.  See `cmake/FindLcmCoretypes.cmake`.
 */
#ifndef __lcm_coretypes_h__
#define __lcm_coretypes_h__

#include <stdint.h>
#include <string.h>

typedef int __lcm_buffer_size;
typedef uint64_t (*__lcm_hash_ptr_fn)(void);

typedef struct __lcm_hash_ptr __lcm_hash_ptr;
struct __lcm_hash_ptr {
  const __lcm_hash_ptr* parent;
  void* v;
};

#ifdef __cplusplus
extern "C" {
#endif

static inline __lcm_buffer_size __int32_t_encoded_array_size(const int32_t* p, __lcm_buffer_size n) {
  (void)p;
  return (__lcm_buffer_size)(n * (__lcm_buffer_size)sizeof(int32_t));
}

static inline __lcm_buffer_size __int32_t_encode_array(void* buf, __lcm_buffer_size offset,
                                                       __lcm_buffer_size maxlen, const int32_t* p,
                                                       __lcm_buffer_size elements) {
  __lcm_buffer_size total = (__lcm_buffer_size)(elements * 4);
  if (maxlen < total) return -1;
  uint8_t* out = (uint8_t*)buf + offset;
  for (__lcm_buffer_size i = 0; i < elements; ++i) {
    uint32_t v = (uint32_t)p[i];
    out[4 * i + 0] = (uint8_t)((v >> 24) & 0xff);
    out[4 * i + 1] = (uint8_t)((v >> 16) & 0xff);
    out[4 * i + 2] = (uint8_t)((v >> 8) & 0xff);
    out[4 * i + 3] = (uint8_t)(v & 0xff);
  }
  return total;
}

static inline __lcm_buffer_size __int32_t_decode_array(const void* buf, __lcm_buffer_size offset,
                                                       __lcm_buffer_size maxlen, int32_t* p,
                                                       __lcm_buffer_size elements) {
  __lcm_buffer_size total = (__lcm_buffer_size)(elements * 4);
  if (maxlen < total) return -1;
  const uint8_t* in = (const uint8_t*)buf + offset;
  for (__lcm_buffer_size i = 0; i < elements; ++i) {
    p[i] = (int32_t)(((uint32_t)in[4 * i + 0] << 24) | ((uint32_t)in[4 * i + 1] << 16) |
                     ((uint32_t)in[4 * i + 2] << 8) | (uint32_t)in[4 * i + 3]);
  }
  return total;
}

static inline __lcm_buffer_size __uint64_t_encoded_array_size(const uint64_t* p,
                                                              __lcm_buffer_size n) {
  (void)p;
  return (__lcm_buffer_size)(n * (__lcm_buffer_size)sizeof(uint64_t));
}

static inline __lcm_buffer_size __uint64_t_encode_array(void* buf, __lcm_buffer_size offset,
                                                        __lcm_buffer_size maxlen, const uint64_t* p,
                                                        __lcm_buffer_size elements) {
  __lcm_buffer_size total = (__lcm_buffer_size)(elements * 8);
  if (maxlen < total) return -1;
  uint8_t* out = (uint8_t*)buf + offset;
  for (__lcm_buffer_size i = 0; i < elements; ++i) {
    uint64_t v = p[i];
    for (int b = 0; b < 8; ++b) {
      out[8 * i + b] = (uint8_t)((v >> (56 - 8 * b)) & 0xff);
    }
  }
  return total;
}

static inline __lcm_buffer_size __uint64_t_decode_array(const void* buf, __lcm_buffer_size offset,
                                                        __lcm_buffer_size maxlen, uint64_t* p,
                                                        __lcm_buffer_size elements) {
  __lcm_buffer_size total = (__lcm_buffer_size)(elements * 8);
  if (maxlen < total) return -1;
  const uint8_t* in = (const uint8_t*)buf + offset;
  for (__lcm_buffer_size i = 0; i < elements; ++i) {
    uint64_t v = 0;
    for (int b = 0; b < 8; ++b) {
      v = (v << 8) | (uint64_t)in[8 * i + b];
    }
    p[i] = v;
  }
  return total;
}

#ifdef __cplusplus
}
#endif

#endif /* __lcm_coretypes_h__ */
