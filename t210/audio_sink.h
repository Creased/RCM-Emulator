#pragma once

#include <cstddef>
#include <cstdint>

// Interleaved signed 16-bit stereo, left then right. The emulation thread
// owns the sink. Each new take replaces last_audio.wav at its first frame.
constexpr size_t AUDIO_PCM_MAX_FRAMES = 4u * 1024u * 1024u;

// A completed PIO take is played in one go, independent of guest pacing.
void audio_output(const int16_t *samples, size_t frames, uint32_t rate,
                  bool truncated);

// A DMA stream can span many periods. Stop also finalizes the WAV on reset
// or shutdown. It leaves already queued sound to drain without blocking.
void audio_stream_start(uint32_t rate);
void audio_stream_submit(const int16_t *samples, size_t frames);
void audio_stream_stop();
