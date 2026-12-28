#include "vad.h"
#include <errno.h>
#include <fvad.h>

static Fvad *vad_inst;

int vad_init(void)
{
    if (vad_inst != NULL)
    {
        return 0;
    }
    Fvad *vad = fvad_new();
    if (vad == NULL)
    {
        return -ENOMEM;
    }
    int ret = fvad_set_sample_rate(vad, 16000);
    if (ret < 0)
    {
        fvad_free(vad);
        return -EINVAL;
    }
    ret = fvad_set_mode(vad, 2);
    if (ret < 0)
    {
        fvad_free(vad);
        return -EINVAL;
    }
    vad_inst = vad;
    return 0;
}

int vad_process_frame(const int16_t *samples, size_t sample_count)
{
    if (vad_inst == NULL)
    {
        return -ENODEV;
    }

    return fvad_process(vad_inst, samples, sample_count);
}
