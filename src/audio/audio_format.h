#ifndef AUDIO_FORMAT_H
#define AUDIO_FORMAT_H

#define PCM_RATE_HZ 16000
#define PCM_BITS 16
#define PCM_CHANNELS 1
#define PCM_DURATION_MS 20
#define PCM_SAMPLES (PCM_RATE_HZ * PCM_DURATION_MS / 1000)
#define PCM_BYTES (PCM_SAMPLES * PCM_CHANNELS * (PCM_BITS / 8))
#define PRE_ROLL_MS 500
#define PRE_ROLL_FRAMES (PRE_ROLL_MS / PCM_DURATION_MS)
#define LIVE_BUFFER_FRAMES 7

_Static_assert(PCM_RATE_HZ * PCM_DURATION_MS % 1000 == 0, "Partial PCM sample");
_Static_assert(PCM_BITS == 16 && PCM_CHANNELS == 1, "Expected mono int16_t PCM");
_Static_assert(PRE_ROLL_MS % PCM_DURATION_MS == 0, "Partial pre-roll frame");

#endif
