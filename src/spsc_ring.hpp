#pragma once
#include <stdint.h>

// Single-producer / single-consumer lock-free ring (drops oldest on overflow)
template <typename T, size_t CAPACITY>
struct SpscRing {
  T buf[CAPACITY];
  volatile uint32_t head = 0; // write index
  volatile uint32_t tail = 0; // read index

  inline void reset() {
    __atomic_store_n(&head, 0, __ATOMIC_RELAXED);
    __atomic_store_n(&tail, 0, __ATOMIC_RELAXED);
  }
  inline void push(const T& v) {
    uint32_t h = __atomic_load_n(&head, __ATOMIC_RELAXED);
    uint32_t t = __atomic_load_n(&tail, __ATOMIC_ACQUIRE);
    uint32_t next = (h + 1) % CAPACITY;
    if (next == t) { // full -> drop oldest
      t = (t + 1) % CAPACITY;
      __atomic_store_n(&tail, t, __ATOMIC_RELEASE);
    }
    buf[h] = v;
    __atomic_store_n(&head, next, __ATOMIC_RELEASE);
  }
  inline bool pop(T& out) {
    uint32_t t = __atomic_load_n(&tail, __ATOMIC_RELAXED);
    uint32_t h = __atomic_load_n(&head, __ATOMIC_ACQUIRE);
    if (t == h) return false; // empty
    out = buf[t];
    uint32_t next = (t + 1) % CAPACITY;
    __atomic_store_n(&tail, next, __ATOMIC_RELEASE);
    return true;
  }
};
