// jpegbench in.ppm quality runs: JPEG (libjpeg-turbo, 4:2:0, optimized
// Huffman tables) encode and decode in memory, best of runs, plus RGB PSNR
// and luma SSIM. DECODED_OUT=path also writes the decoded image as PPM.
#include <turbojpeg.h>
#include "benchcommon.h"

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]);
  int w, h;
  unsigned char *rgb = readPPM(argv[1], &w, &h);
  size_t n = (size_t)w * h * 3;
  unsigned char *dec = malloc(n);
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
  writeDecoded(dec, (size_t)w * 3, w, h);
  printf("jpeg q%d size %zu encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", q, size, be, bd,
         psnr(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h), ssim(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h));
  return 0;
}
