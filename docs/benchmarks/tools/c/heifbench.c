// heifbench in.ppm quality runs: HEIC encode and decode in memory with
// libheif, best of runs, plus RGB PSNR and luma SSIM of the decoded image.
#include <libheif/heif.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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
  FILE *f = fopen(argv[1], "rb");
  int w, h, mx;
  if (fscanf(f, "P6 %d %d %d", &w, &h, &mx) != 3) return 3;
  fgetc(f);
  unsigned char *rgb = malloc((size_t)w * h * 3);
  if (fread(rgb, 1, (size_t)w * h * 3, f) != (size_t)w * h * 3) return 4;
  fclose(f);

  struct heif_image *img;
  check(heif_image_create(w, h, heif_colorspace_RGB, heif_chroma_interleaved_RGB, &img));
  check(heif_image_add_plane(img, heif_channel_interleaved, w, h, 8));
  int stride;
  uint8_t *pl = heif_image_get_plane(img, heif_channel_interleaved, &stride);
  for (int y = 0; y < h; y++) memcpy(pl + (size_t)y * stride, rgb + (size_t)y * w * 3, (size_t)w * 3);

  double best_enc = 1e9, best_dec = 1e9, psnr = 0, ss = 0;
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
      double sq = 0;
      for (int y = 0; y < h; y++)
        for (int x = 0; x < w * 3; x++) {
          double d = (double)rgb[(size_t)y * w * 3 + x] - dp[(size_t)y * ds + x];
          sq += d * d;
        }
      psnr = 10 * log10(255.0 * 255.0 * w * h * 3 / sq);
      ss = ssim(rgb, (size_t)w * 3, dp, (size_t)ds, w, h);
    }
    heif_image_release(dec);
    heif_image_handle_release(hd);
    heif_context_free(dctx);
  }
  printf("heic q%d size %zu encode %.3f s decode %.3f s psnr %.2f dB ssim %.5f\n", q, out.n, best_enc, best_dec, psnr, ss);
  return 0;
}
