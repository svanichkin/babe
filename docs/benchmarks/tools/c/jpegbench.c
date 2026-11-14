// jpegbench in.ppm quality runs: JPEG (libjpeg-turbo, 4:2:0, optimized
// Huffman tables) encode and decode in memory, best of runs, plus RGB PSNR
// and luma SSIM.
#include <turbojpeg.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>


// ssim is the mean SSIM of luma (0.299 R + 0.587 G + 0.114 B) over 8x8
// windows at a 4 pixel step, as the BABE experiments measure it. a and b are
// RGB with row strides sa and sb in bytes.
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

static double now(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec + t.tv_nsec / 1e9;
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]);
  FILE *f = fopen(argv[1], "rb");
  int w, h, mx;
  if (fscanf(f, "P6 %d %d %d", &w, &h, &mx) != 3) return 3;
  fgetc(f);
  size_t n = (size_t)w * h * 3;
  unsigned char *rgb = malloc(n), *dec = malloc(n);
  if (fread(rgb, 1, n, f) != n) return 4;
  fclose(f);
  tjhandle c = tj3Init(TJINIT_COMPRESS), d = tj3Init(TJINIT_DECOMPRESS);
  tj3Set(c, TJPARAM_QUALITY, q);
  tj3Set(c, TJPARAM_SUBSAMP, TJSAMP_420);
  tj3Set(c, TJPARAM_OPTIMIZE, 1);
  unsigned char *jpg = NULL;
  size_t size = 0;
  double be = 1e9, bd = 1e9;
  for (int r = 0; r < runs; r++) {
    double t0 = now();
    if (tj3Compress8(c, rgb, w, 0, h, TJPF_RGB, &jpg, &size) < 0) { fprintf(stderr, "%s\n", tj3GetErrorStr(c)); return 5; }
    double t1 = now();
    if (t1 - t0 < be) be = t1 - t0;
    t0 = now();
    if (tj3DecompressHeader(d, jpg, size) < 0 || tj3Decompress8(d, jpg, size, dec, 0, TJPF_RGB) < 0) { fprintf(stderr, "%s\n", tj3GetErrorStr(d)); return 6; }
    t1 = now();
    if (t1 - t0 < bd) bd = t1 - t0;
  }
  double sq = 0;
  for (size_t i = 0; i < n; i++) { double x = (double)rgb[i] - dec[i]; sq += x * x; }
  printf("jpeg q%d size %zu encode %.3f s decode %.3f s psnr %.2f dB ssim %.5f\n", q, size, be, bd, 10 * log10(255.0 * 255.0 * n / sq), ssim(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h));
  return 0;
}
