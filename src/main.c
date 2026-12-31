#include "app_control.h"
#include "boot_clock.h"

#include <zephyr/random/random.h>
#include <zephyr/sys/printk.h>

#ifdef PROJECTAOX_BENCH_STORAGE
int bench_storage_test(void);
#elif defined(PROJECTAOX_BENCH_INPUTS)
int bench_inputs_test(void);
#endif

static uint64_t boot_id;

uint64_t boot_clock_id(void)
{
  return boot_id;
}

int main(void)
{
  boot_id = sys_rand64_get();
#ifdef PROJECTAOX_BENCH_STORAGE
  int ret = bench_storage_test();
  printk("Aox storage test final result %d\n", ret);
  return ret;
#elif defined(PROJECTAOX_BENCH_INPUTS)
  int ret = bench_inputs_test();
  printk("Input bench final result %d\n", ret);
  return ret;
#else
  app_start();
#endif
  return 0;
}
