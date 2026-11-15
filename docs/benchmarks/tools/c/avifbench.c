// avifbench in.ppm quality runs [speed]: AVIF encode and decode in memory
// with libavif (8-bit 4:2:0, the codec's default speed unless given, all
// cores), best of runs, plus RGB PSNR and luma SSIM.
#include <avif/avif.h>
#include <unistd.h>
#include "benchcommon.h"

static void check(avifResult r, const char *what) {
  if (r != AVIF_RESULT_OK) {
    fprintf(stderr, "avif error (%s): %s\n", what, avifResultToString(r));
    exit(1);
  }
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]), speed = argc > 4 ? atoi(argv[4]) : AVIF_SPEED_DEFAULT;
  int w, h;
  unsigned char *src = readPPM(argv[1], &w, &h);
  int threads = (int)sysconf(_SC_NPROCESSORS_ONLN);
  avifRGBImage rgb;
  avifImage *img = avifImageCreate(w, h, 8, AVIF_PIXEL_FORMAT_YUV420);
  avifRGBImageSetDefaults(&rgb, img);
  rgb.format = AVIF_RGB_FORMAT_RGB;
  rgb.pixels = src;
  rgb.rowBytes = (uint32_t)w * 3;
  avifRWData out = AVIF_DATA_EMPTY;
  unsigned char *dec = malloc((size_t)w * h * 3);
  double be = 1e9, bd = 1e9;
  for (int r = 0; r < runs; r++) {
    avifRWDataFree(&out);
    double t0 = now();
    check(avifImageRGBToYUV(img, &rgb), "rgb to yuv");
    avifEncoder *enc = avifEncoderCreate();
    enc->quality = q;
    enc->speed = speed;
    enc->maxThreads = threads;
    check(avifEncoderWrite(enc, img, &out), "encode");
    avifEncoderDestroy(enc);
    double t1 = now();
    if (t1 - t0 < be) be = t1 - t0;

    t0 = now();
    avifDecoder *d = avifDecoderCreate();
    d->maxThreads = threads;
    avifImage *di = avifImageCreateEmpty();
    check(avifDecoderReadMemory(d, di, out.data, out.size), "decode");
    avifRGBImage drgb;
    avifRGBImageSetDefaults(&drgb, di);
    drgb.format = AVIF_RGB_FORMAT_RGB;
    drgb.pixels = dec;
    drgb.rowBytes = (uint32_t)w * 3;
    check(avifImageYUVToRGB(di, &drgb), "yuv to rgb");
    t1 = now();
    if (t1 - t0 < bd) bd = t1 - t0;
    avifImageDestroy(di);
    avifDecoderDestroy(d);
  }
  writeDecoded(dec, (size_t)w * 3, w, h);
  printf("avif q%d size %zu encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", q, out.size, be, bd,
         psnr(src, (size_t)w * 3, dec, (size_t)w * 3, w, h), ssim(src, (size_t)w * 3, dec, (size_t)w * 3, w, h));
  return 0;
}
