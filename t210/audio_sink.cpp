#include "audio_sink.h"

#include <SDL2/SDL.h>
#include <algorithm>
#include <cstdio>
#include <cstdlib>

namespace {
constexpr char Path[] = "last_audio.wav";
constexpr unsigned FrameBytes = 2 * sizeof(int16_t);

struct Take {
  uint32_t rate = 0;
  FILE *wav = nullptr;
  size_t frames = 0;
  bool started = false, truncated = false;
};
Take take;
SDL_AudioDeviceID device = 0;

bool write_header(FILE *f, uint32_t rate, size_t frames) {
  auto u32 = [f](uint32_t v) {
    v = SDL_SwapLE32(v);
    return fwrite(&v, 4, 1, f) == 1;
  };
  auto u16 = [f](uint16_t v) {
    v = SDL_SwapLE16(v);
    return fwrite(&v, 2, 1, f) == 1;
  };
  uint32_t bytes = uint32_t(frames * FrameBytes);
  return fwrite("RIFF", 4, 1, f) == 1 && u32(36 + bytes) &&
         fwrite("WAVEfmt ", 8, 1, f) == 1 && u32(16) && u16(1) && u16(2) &&
         u32(rate) && u32(rate * FrameBytes) && u16(FrameBytes) && u16(16) &&
         fwrite("data", 4, 1, f) == 1 && u32(bytes);
}

bool write_samples(FILE *f, const int16_t *samples, size_t frames) {
#if SDL_BYTEORDER == SDL_BIG_ENDIAN
  while (frames--) {
    uint16_t pair[] = {SDL_SwapLE16(samples[0]), SDL_SwapLE16(samples[1])};
    if (fwrite(pair, FrameBytes, 1, f) != 1)
      return false;
    samples += 2;
  }
  return true;
#else
  return fwrite(samples, FrameBytes, frames, f) == frames;
#endif
}

void open_device(bool live) {
  if (device) {
    SDL_CloseAudioDevice(device);
    device = 0;
  }
  if (getenv("RCM_EMU_NO_AUDIO"))
    return;
  if (!SDL_WasInit(SDL_INIT_AUDIO) && SDL_InitSubSystem(SDL_INIT_AUDIO) < 0) {
    printf("[audio] no audio subsystem (%s) - WAV only\n", SDL_GetError());
    return;
  }
  SDL_AudioSpec want{};
  want.freq = int(take.rate);
  want.format = AUDIO_S16SYS;
  want.channels = 2;
  want.samples = live ? 512 : 4096;
  // The device must accept the decoded format and rate unchanged.
  device = SDL_OpenAudioDevice(nullptr, 0, &want, nullptr, 0);
  if (!device)
    printf("[audio] no device (%s) - WAV only\n", SDL_GetError());
}

void submit(const int16_t *samples, size_t frames, bool live) {
  if (!take.rate || !samples || !frames)
    return;
  bool first = !take.started;
  if (first) {
    take.started = true;
    take.wav = fopen(Path, "wb");
    if (!take.wav)
      printf("[audio] could not open %s\n", Path);
  }
  // Capture exactly what came from the decoder, before any host queue
  // limit. No capture buffer grows with the length of a cyclic stream.
  if (take.wav) {
    size_t count = std::min(frames, AUDIO_PCM_MAX_FRAMES - take.frames);
    take.truncated |= count < frames;
    if ((first && !write_header(take.wav, take.rate, 0)) ||
        (count && !write_samples(take.wav, samples, count))) {
      printf("[audio] could not write %s\n", Path);
      fclose(take.wav);
      take.wav = nullptr;
    } else {
      take.frames += count;
    }
  }

  if (first)
    open_device(live);
  if (!device)
    return;
  if (live) {
    // A fast guest can outrun the speakers. Limit preview latency to a
    // quarter second and the enqueue work to one bounded copy per period.
    size_t limit = std::clamp<size_t>(take.rate / 4, 1, 65536);
    size_t queued = SDL_GetQueuedAudioSize(device) / FrameBytes;
    if (queued >= limit)
      return;
    frames = std::min(frames, limit - queued);
  } else {
    frames = std::min(frames, AUDIO_PCM_MAX_FRAMES);
  }
  if (SDL_QueueAudio(device, samples, Uint32(frames * FrameBytes)) < 0) {
    printf("[audio] queue failed (%s) - WAV only\n", SDL_GetError());
    SDL_CloseAudioDevice(device);
    device = 0;
    return;
  }
  if (first) {
    SDL_PauseAudioDevice(device, 0);
    if (live)
      printf("[audio] streaming %u Hz stereo\n", take.rate);
    else
      printf("[audio] playing %.2f s on the host at %u Hz stereo\n",
             double(frames) / take.rate, take.rate);
  }
}
} // namespace

void audio_stream_start(uint32_t rate) {
  audio_stream_stop();
  if (rate && rate <= UINT32_MAX / FrameBytes)
    take.rate = rate;
}

void audio_stream_submit(const int16_t *samples, size_t frames) {
  submit(samples, frames, true);
}

void audio_stream_stop() {
  if (take.wav) {
    bool ok = !fseek(take.wav, 0, SEEK_SET) &&
              write_header(take.wav, take.rate, take.frames);
    if (fclose(take.wav) || !ok)
      printf("[audio] could not finalize %s\n", Path);
    else
      printf("[audio] wrote %s: %zu frames, %u Hz stereo%s\n", Path,
             take.frames, take.rate, take.truncated ? " (truncated)" : "");
    fflush(stdout);
  }
  take = {};
}

void audio_output(const int16_t *samples, size_t frames, uint32_t rate,
                  bool truncated) {
  if (!samples || !frames)
    return;
  audio_stream_start(rate);
  take.truncated = truncated;
  submit(samples, frames, false);
  audio_stream_stop();
}
