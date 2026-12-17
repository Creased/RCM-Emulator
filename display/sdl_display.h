#ifndef SDL_DISPLAY_H
#define SDL_DISPLAY_H

#include <unicorn/unicorn.h>

struct EmuState;

bool sdl_display_init();
// Translated reads can fault and must run on the guest frame clock.
bool sdl_display_translated(const EmuState *state, unsigned head);
// Guest frame boundary for translated, one-shot or requested snapshots.
void sdl_display_frame(EmuState *state, unsigned head);
void sdl_display_update(EmuState *state, uc_engine *uc);
bool sdl_display_poll_events(EmuState *state, uc_engine *uc);
void sdl_display_shutdown();

#endif // SDL_DISPLAY_H
