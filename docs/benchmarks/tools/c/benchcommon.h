// Shared helpers of the lossy codec benchmarks: PPM input, timing, RGB PSNR
// and luma SSIM as the BABE experiments measure them.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// ssim is the mean SSIM of luma (0.299 R + 0.587 G + 0.114 B) over 8x8
// windows at a 4 pixel step. a and b are RGB with row strides sa and sb in
// bytes.
static double ssim(const unsigned char *a, size_t sa, const unsigned char *b, size_t sb, int w, int h) {
  const double c1 = 6.5025, c2 = 58.5225;
  double total = 0;
  long n = 0;
  for (int y = 0; y + 8 <= h; y += 4)
    for (int x = 0; x + 8 <= w; x += 4) {
      double s1 = 0, s2 = 0, s11 = 0, s22 = 0, s12 = 0;
      for (int yy = 0; yy < 8; yy++)
        for (int xx = 0; xx < 8; xx++) {
          const unsigned char *p = a + (size_t)(y + yy) * sa + (size_t)(x + xx) * 3;
          const unsigned char *q = b + (size_t)(y + yy) * sb + (size_t)(x + xx) * 3;
          double va = 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
          double vb = 0.299 * q[0] + 0.587 * q[1] + 0.114 * q[2];
          s1 += va; s2 += vb; s11 += va * va; s22 += vb * vb; s12 += va * vb;
        }
      double m1 = s1 / 64, m2 = s2 / 64;
      double v1 = s11 / 64 - m1 * m1, v2 = s22 / 64 - m2 * m2, cov = s12 / 64 - m1 * m2;
      total += ((2 * m1 * m2 + c1) * (2 * cov + c2)) / ((m1 * m1 + m2 * m2 + c1) * (v1 + v2 + c2));
      n++;
    }
  return total / n;
}

// psnr is the RGB PSNR of b against a (row strides sa and sb in bytes).
static double psnr(const unsigned char *a, size_t sa, const unsigned char *b, size_t sb, int w, int h) {
  double sq = 0;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w * 3; x++) {
      double d = (double)a[(size_t)y * sa + x] - b[(size_t)y * sb + x];
      sq += d * d;
    }
  return sq == 0 ? 99 : 10 * log10(255.0 * 255.0 * w * h * 3 / sq);
}

static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec / 1e9;
}

// readPPM reads a binary RGB PPM.
static unsigned char *readPPM(const char *path, int *w, int *h) {
  FILE *f = fopen(path, "rb");
  int mx;
  if (!f || fscanf(f, "P6 %d %d %d", w, h, &mx) != 3) exit(3);
  fgetc(f);
  size_t n = (size_t)*w * *h * 3;
  unsigned char *rgb = malloc(n);
  if (fread(rgb, 1, n, f) != n) exit(4);
  fclose(f);
  return rgb;
}

// writeDecoded writes the decoded RGB (row stride in bytes) as a binary PPM
// to the path in DECODED_OUT, if set.
static void writeDecoded(const unsigned char *rgb, size_t stride, int w, int h) {
  const char *path = getenv("DECODED_OUT");
  if (!path || !*path) return;
  FILE *f = fopen(path, "wb");
  if (!f) exit(7);
  fprintf(f, "P6\n%d %d\n255\n", w, h);
  for (int y = 0; y < h; y++) fwrite(rgb + (size_t)y * stride, 1, (size_t)w * 3, f);
  fclose(f);
}
