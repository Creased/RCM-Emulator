#pragma once

#include "write_tracker.h"
#include <cstdio>
#include <unicorn/unicorn.h>

// With UC_TLB_CPU, Unicorn 2.1 reports the translated physical address to
// this hook. The BPMP and non-MMU CPU guests already use physical addresses.
inline void track_cpu_stores(uc_engine *uc, WriteTracker &tracker, bool high = false) {
  if (!tracker.active())
    return;
  uc_hook hook;
  auto store = +[](uc_engine *, uc_mem_type, uint64_t address, int size,
                   int64_t, void *opaque) {
    if (size > 0)
      static_cast<WriteTracker *>(opaque)->physical(address, size);
  };
  if (uc_hook_add(uc, &hook, UC_HOOK_MEM_WRITE, (void *)store, &tracker,
                  IRAM_BASE, (high ? DRAM_4G_END : DRAM_HIGH_BASE) - 1) != UC_ERR_OK) {
    tracker.disable();
    std::fprintf(stderr, "[writes] hook unavailable, using byte comparisons\n");
  }
}
