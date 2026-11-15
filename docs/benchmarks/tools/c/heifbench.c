// heifbench in.ppm quality runs: HEIC encode and decode in memory with
// libheif (x265, its default 4:2:0; multithreaded), best of runs, plus RGB
// PSNR and luma SSIM. DECODED_OUT=path also writes the decoded image as PPM.
#include <libheif/heif.h>
#include "benchcommon.h"

struct buf { unsigned char *p; size_t n, cap; };

static struct heif_error write_cb(struct heif_context *ctx, const void *data, size_t size, void *userdata) {
  struct buf *b = userdata;
  if (b->n + size > b->cap) {
    b->cap = (b->n + size) * 2;
    b->p = realloc(b->p, b->cap);
  }
  memcpy(b->p + b->n, data, size);
  b->n += size;
  struct heif_error ok = {heif_error_Ok, heif_suberror_Unspecified, "ok"};
  return ok;
}

static void check(struct heif_error e) {
  if (e.code != heif_error_Ok) {
    fprintf(stderr, "heif error: %s\n", e.message);
    exit(1);
  }
}

int main(int argc, char **argv) {
  if (argc < 4) return 2;
  int q = atoi(argv[2]), runs = atoi(argv[3]);
  int w, h;
  unsigned char *rgb = readPPM(argv[1], &w, &h);
  struct heif_image *img;
  check(heif_image_create(w, h, heif_colorspace_RGB, heif_chroma_interleaved_RGB, &img));
  check(heif_image_add_plane(img, heif_channel_interleaved, w, h, 8));
  int stride;
  uint8_t *pl = heif_image_get_plane(img, heif_channel_interleaved, &stride);
  for (int y = 0; y < h; y++) memcpy(pl + (size_t)y * stride, rgb + (size_t)y * w * 3, (size_t)w * 3);

  double best_enc = 1e9, best_dec = 1e9, ps = 0, ss = 0;
  struct buf out = {0};
  for (int r = 0; r < runs; r++) {
    out.n = 0;
    double t0 = now();
    struct heif_context *ctx = heif_context_alloc();
    struct heif_encoder *enc;
    check(heif_context_get_encoder_for_format(ctx, heif_compression_HEVC, &enc));
    check(heif_encoder_set_lossy_quality(enc, q));
    check(heif_context_encode_image(ctx, img, enc, NULL, NULL));
    struct heif_writer wr = {1, write_cb};
    check(heif_context_write(ctx, &wr, &out));
    double t1 = now();
    heif_encoder_release(enc);
    heif_context_free(ctx);
    if (t1 - t0 < best_enc) best_enc = t1 - t0;

    t0 = now();
    struct heif_context *dctx = heif_context_alloc();
    check(heif_context_read_from_memory_without_copy(dctx, out.p, out.n, NULL));
    struct heif_image_handle *hd;
    check(heif_context_get_primary_image_handle(dctx, &hd));
    struct heif_image *dec;
    check(heif_decode_image(hd, &dec, heif_colorspace_RGB, heif_chroma_interleaved_RGB, NULL));
    t1 = now();
    if (t1 - t0 < best_dec) best_dec = t1 - t0;
    if (r == 0) {
      int ds;
      const uint8_t *dp = heif_image_get_plane_readonly(dec, heif_channel_interleaved, &ds);
      ps = psnr(rgb, (size_t)w * 3, dp, (size_t)ds, w, h);
      ss = ssim(rgb, (size_t)w * 3, dp, (size_t)ds, w, h);
      writeDecoded(dp, (size_t)ds, w, h);
    }
    heif_image_release(dec);
    heif_image_handle_release(hd);
    heif_context_free(dctx);
  }
  printf("heic q%d size %zu encode %.6f s decode %.6f s psnr %.2f dB ssim %.5f\n", q, out.n, best_enc, best_dec, ps, ss);
  return 0;
}
