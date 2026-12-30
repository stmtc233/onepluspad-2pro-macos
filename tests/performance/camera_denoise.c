// SPDX-License-Identifier: BSD-2-Clause-Patent
// Compare the same 420v frames across revisions. Time the six strips together,
// excluding input generation and the digest of output and temporal history.
#include "ErhaiCameraIsp.h"
#include <stdio.h>
#include <sys/resource.h>
#include <time.h>

static double cpu_ms(void)
{
  struct rusage r;
  if (getrusage(RUSAGE_SELF, &r)) abort();
  return (r.ru_utime.tv_sec + r.ru_stime.tv_sec) * 1000.0 +
         (r.ru_utime.tv_usec + r.ru_stime.tv_usec) / 1000.0;
}

static uint32_t measure(unsigned w, unsigned h)
{
  const size_t y = w * h, bytes = y + y / 2;
  uint8_t *input = calloc(3, bytes);
  if (!input) abort();
  uint8_t *history = input + bytes, *out = history + bytes;
  // ErhaiCameraIsp.h's noiseLevel 128 (8x effective gain), tightly packed planes.
  ErhaiIspDenoiseJob job = {
      input, input + y, history, history + y, out, out + y, w, w, w, h,
      15, 23, 28, 26, 8, 34, 14, 15, 64, 72, 910, 1024, 0, 6,
  };
  uint32_t seed = 1, digest = 2166136261u;
  for (unsigned i = 0; i < 24; ++i) {
    for (size_t j = 0; j < bytes; ++j) {
      seed = seed * 1664525u + 1013904223u;
      input[j] = (uint8_t)(17 * (j / w) + (j % w) / 4 + (seed >> 24) % 29 + i);
    }
    job.prevValid = i != 0;
    double cpu = cpu_ms();
    uint64_t start = clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW);
    dispatch_apply_f(job.strips, dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0),
                     &job, erhaiIspDenoiseStrip);
    uint64_t elapsed = clock_gettime_nsec_np(CLOCK_MONOTONIC_RAW) - start;
    cpu = cpu_ms() - cpu;
    for (size_t j = 0; j < 2 * bytes; ++j)
      digest = (digest ^ history[j]) * 16777619u;
    if (i >= 4)
      printf("%u,%u,%u,%.6f,%.3f,%08x\n", w, h, i - 3, elapsed / 1e6, cpu, digest);
  }
  free(input);
  return digest;
}

int main(void)
{
  puts("width,height,frame,wall_ms,cpu_ms,digest");
  uint32_t hd = measure(1280, 720);
  uint32_t full = measure(1920, 1080);
  return hd == 0xb51320f1u && full == 0x2e51cfe5u ? 0 : 1;
}
