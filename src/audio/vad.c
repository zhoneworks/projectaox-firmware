#include "vad.h"
#include "audio_format.h"
#include <errno.h>
#include <fvad.h>

static Fvad *vad;

int vad_init(void)
{
  if (!vad) {
    vad = fvad_new();
  }
  return vad ? 0 : -ENOMEM;
}

int vad_reset(void)
{
  if (!vad) {
    return -ENODEV;
  }
  fvad_reset(vad);
  int ret = fvad_set_sample_rate(vad, PCM_RATE_HZ);
  return ret == 0 ? fvad_set_mode(vad, 2) : ret;
}

int vad_process_frame(const int16_t *samples, size_t count)
{
  return vad ? fvad_process(vad, samples, count) : -ENODEV;
}
