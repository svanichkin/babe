// webpbench in.ppm quality runs: WebP lossy encode and decode in memory with
// libwebp (method 4, the default; single thread), best of runs, plus RGB
// PSNR and luma SSIM.
#include <webp/decode.h>
#include <webp/encode.h>
#include "benchcommon.h"

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]);
  int w, h;
  unsigned char *rgb = readPPM(argv[1], &w, &h);
  uint8_t *out = NULL, *dec = NULL;
  size_t size = 0;
  double be = 1e9, bd = 1e9;
  for (int r = 0; r < runs; r++) {
    if (out) WebPFree(out);
    double t0 = now();
    size = WebPEncodeRGB(rgb, w, h, w * 3, (float)q, &out);
    double t1 = now();
    if (size == 0) {
      fprintf(stderr, "webp encode failed\n");
      return 5;
    }
    if (t1 - t0 < be) be = t1 - t0;
    if (dec) WebPFree(dec);
    int dw, dh;
    t0 = now();
    dec = WebPDecodeRGB(out, size, &dw, &dh);
    t1 = now();
    if (!dec || dw != w || dh != h) {
      fprintf(stderr, "webp decode failed\n");
      return 6;
    }
    if (t1 - t0 < bd) bd = t1 - t0;
  }
  writeDecoded(dec, (size_t)w * 3, w, h);
  printf("webp q%d size %zu encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", q, size, be, bd,
         psnr(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h), ssim(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h));
  return 0;
}
