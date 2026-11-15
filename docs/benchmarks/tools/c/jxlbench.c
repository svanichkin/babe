// jxlbench in.ppm quality runs [effort]: JPEG XL lossy encode and decode in
// memory with libjxl (quality mapped to a distance as cjxl does, effort 7 by
// default, multithreaded), best of runs, plus RGB PSNR and luma SSIM.
#include <jxl/decode.h>
#include <jxl/encode.h>
#include <jxl/thread_parallel_runner.h>
#include "benchcommon.h"

static void check(int ok, const char *what) {
  if (!ok) {
    fprintf(stderr, "jxl error: %s\n", what);
    exit(1);
  }
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]), effort = argc > 4 ? atoi(argv[4]) : 7;
  int w, h;
  unsigned char *rgb = readPPM(argv[1], &w, &h);
  size_t n = (size_t)w * h * 3;
  unsigned char *dec = malloc(n);
  void *runner = JxlThreadParallelRunnerCreate(NULL, JxlThreadParallelRunnerDefaultNumWorkerThreads());
  JxlPixelFormat pf = {3, JXL_TYPE_UINT8, JXL_NATIVE_ENDIAN, 0};
  size_t cap = n + (1 << 20), size = 0;
  unsigned char *out = malloc(cap);
  double be = 1e9, bd = 1e9;
  for (int r = 0; r < runs; r++) {
    double t0 = now();
    JxlEncoder *enc = JxlEncoderCreate(NULL);
    check(JxlEncoderSetParallelRunner(enc, JxlThreadParallelRunner, runner) == JXL_ENC_SUCCESS, "runner");
    JxlBasicInfo bi;
    JxlEncoderInitBasicInfo(&bi);
    bi.xsize = w, bi.ysize = h, bi.bits_per_sample = 8, bi.num_color_channels = 3;
    bi.uses_original_profile = JXL_FALSE;
    check(JxlEncoderSetBasicInfo(enc, &bi) == JXL_ENC_SUCCESS, "basic info");
    JxlColorEncoding ce;
    JxlColorEncodingSetToSRGB(&ce, JXL_FALSE);
    check(JxlEncoderSetColorEncoding(enc, &ce) == JXL_ENC_SUCCESS, "color");
    JxlEncoderFrameSettings *fs = JxlEncoderFrameSettingsCreate(enc, NULL);
    JxlEncoderSetFrameDistance(fs, JxlEncoderDistanceFromQuality((float)q));
    JxlEncoderFrameSettingsSetOption(fs, JXL_ENC_FRAME_SETTING_EFFORT, effort);
    check(JxlEncoderAddImageFrame(fs, &pf, rgb, n) == JXL_ENC_SUCCESS, "frame");
    JxlEncoderCloseInput(enc);
    unsigned char *next = out;
    size_t avail = cap;
    JxlEncoderStatus st;
    while ((st = JxlEncoderProcessOutput(enc, &next, &avail)) == JXL_ENC_NEED_MORE_OUTPUT) {
      size_t used = next - out;
      cap *= 2;
      out = realloc(out, cap);
      next = out + used, avail = cap - used;
    }
    check(st == JXL_ENC_SUCCESS, "encode");
    size = next - out;
    JxlEncoderDestroy(enc);
    double t1 = now();
    if (t1 - t0 < be) be = t1 - t0;

    t0 = now();
    JxlDecoder *d = JxlDecoderCreate(NULL);
    check(JxlDecoderSetParallelRunner(d, JxlThreadParallelRunner, runner) == JXL_DEC_SUCCESS, "dec runner");
    check(JxlDecoderSubscribeEvents(d, JXL_DEC_FULL_IMAGE) == JXL_DEC_SUCCESS, "events");
    JxlDecoderSetInput(d, out, size);
    JxlDecoderCloseInput(d);
    for (;;) {
      JxlDecoderStatus ds = JxlDecoderProcessInput(d);
      if (ds == JXL_DEC_NEED_IMAGE_OUT_BUFFER) {
        check(JxlDecoderSetImageOutBuffer(d, &pf, dec, n) == JXL_DEC_SUCCESS, "out buffer");
      } else if (ds == JXL_DEC_FULL_IMAGE || ds == JXL_DEC_SUCCESS) {
        break;
      } else {
        check(0, "decode");
      }
    }
    JxlDecoderDestroy(d);
    t1 = now();
    if (t1 - t0 < bd) bd = t1 - t0;
  }
  writeDecoded(dec, (size_t)w * 3, w, h);
  printf("jxl q%d size %zu encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", q, size, be, bd,
         psnr(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h), ssim(rgb, (size_t)w * 3, dec, (size_t)w * 3, w, h));
  return 0;
}
