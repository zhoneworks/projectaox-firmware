/* Exercise the production segmenter with scripted VAD decisions on the target. */
#include "audio/audio_format.h"
#include "audio/vad.h"
#include "audio/voice_segment.h"
#include "battery.h"
#include "device_settings.h"
#include "ble/pairing_button.h"
#include <errno.h>
#include <zephyr/sys/printk.h>

#define CHECK(test) do { \
  if (!(test)) { \
    printk("Input bench FAIL line %d: %s\n", __LINE__, #test); \
    return -EIO; \
  } \
} while (0)

static int decision;
static int starts;
static int ends;
static int frames;
static int last;
static bool ordered = true;
static int16_t pcm[PCM_SAMPLES];

int bench_decision(const int16_t *samples, size_t count)
{
  return decision;
}

static void begin(void)
{
  starts++;
}

static void frame(const int16_t *samples, size_t count)
{
  if (count != PCM_SAMPLES || (frames && samples[0] != last + 1)) {
    ordered = false;
  }
  last = samples[0];
  frames++;
}

static void end(void)
{
  ends++;
}

static const struct voice_segment_sink sink = {begin, frame, end};

static int feed(int result, int count)
{
  decision = result;
  for (int i = 0; i < count; i++) {
    pcm[0]++;
    int ret = voice_segment_process(pcm, PCM_SAMPLES, &sink);
    if (ret != 0) {
      return ret;
    }
  }
  return 0;
}

int bench_inputs_test(void)
{
  CHECK(pairing_action(2999, false, false) == BUTTON_NONE);
  CHECK(pairing_action(3000, false, false) == BUTTON_REPAIR);
  CHECK(pairing_action(9999, false, false) == BUTTON_REPAIR);
  CHECK(pairing_action(9999, true, false) == BUTTON_NONE);
  CHECK(pairing_action(10000, true, false) == BUTTON_FACTORY_RESET);
  CHECK(pairing_action(10000, false, false) == BUTTON_NONE);
  CHECK(pairing_action(10001, true, true) == BUTTON_NONE);
  CHECK(pairing_action(10001, false, true) == BUTTON_NONE);
  printk("Input bench button timing PASS\n");

  CHECK(device_name_write_limit(23) == 18);
  CHECK(device_name_write_limit(30) == 25);
  CHECK(device_name_write_limit(31) == 26);
  CHECK(device_name_write_limit(65) == 26);
  CHECK(device_name_valid((const uint8_t *)"测试测试测试", 18));
  CHECK(!device_name_valid((const uint8_t *)"测试测试测试", 17));
  printk("Input bench ATT limits 23, 30, 31, 65 and UTF-8 PASS\n");

  CHECK(!battery_range_valid(3699, 3700));
  CHECK(battery_range_valid(3700, 3760));
  CHECK(!battery_range_valid(3700, 3761));
  CHECK(battery_range_valid(4200, 4250));
  CHECK(!battery_range_valid(4200, 4251));
  CHECK(!battery_range_valid(4000, 3900));
  printk("Input bench erase voltage and spread PASS\n");

  CHECK(vad_init() == 0 && vad_reset() == 0);
  for (int i = 0; i < 200; i++) {
    CHECK(vad_process_frame(pcm, PCM_SAMPLES) == 0);
  }
  CHECK(vad_reset() == 0 && vad_process_frame(pcm, PCM_SAMPLES) == 0);
  printk("Input bench libfvad digital silence and reset PASS\n");

  voice_segment_reset(&sink);
  CHECK(feed(0, 40) == 0 && starts == 0);
  CHECK(feed(1, 9) == 0 && starts == 0);
  CHECK(feed(0, 1) == 0 && feed(1, 2) == 0 && starts == 0);
  CHECK(feed(1, 1) == 0 && starts == 1 && frames == PRE_ROLL_FRAMES);
  CHECK(last == 53 && ordered);
  CHECK(feed(0, 149) == 0 && ends == 0);
  CHECK(feed(1, 1) == 0 && feed(0, 149) == 0 && ends == 0);
  CHECK(feed(0, 1) == 0 && ends == 1 && ordered && frames == PRE_ROLL_FRAMES + 300);
  CHECK(feed(1, 9) == 0 && feed(-EIO, 1) == -EIO);
  CHECK(feed(1, 1) == 0 && starts == 1);
  voice_segment_reset(&sink);
  frames = 0;
  CHECK(feed(1, 10) == 0 && starts == 2 && frames == 10);
  voice_segment_reset(&sink);
  voice_segment_reset(&sink);
  CHECK(ends == 2 && ordered);
  printk("Input bench speech score, pre-roll, trailing silence and reset PASS\n");
  return 0;
}