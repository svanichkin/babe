/* Checks the library: every mode coded and decoded, q100 exact, cut files
 * and bad input refused without a crash. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "babe.h"

static int bad;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL: %s\n", what); bad = 1; } } while (0)

int main(void) {
	int w = 121, h = 87, stride = 4 * 121 + 12;
	uint8_t *pic = malloc((size_t)stride * h);
	memset(pic, 7, (size_t)stride * h);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			uint8_t *p = pic + y * stride + 4 * x;
			p[0] = (uint8_t)(x * 2);
			p[1] = (uint8_t)(y * 2);
			p[2] = (uint8_t)((x / 16 + y / 16) % 2 * 200);
			p[3] = 255;
		}
	static const char *names[] = {"block", "split", "text"};
	static const int qs[] = {0, 20, 70, 100};
	for (int m = 0; m < 3; m++)
		for (int i = 0; i < 4; i++) {
			uint8_t *file = NULL, *out = NULL;
			size_t size = 0;
			int dw = 0, dh = 0;
			char *err = NULL;
			if (babe_encode(pic, w, h, stride, m, qs[i], 0, &file, &size, &err)) {
				printf("FAIL: %s q%d: %s\n", names[m], qs[i], err ? err : "?");
				babe_free(err);
				bad = 1;
				continue;
			}
			if (babe_decode(file, size, &out, &dw, &dh, &err)) {
				printf("FAIL: %s q%d decode: %s\n", names[m], qs[i], err ? err : "?");
				babe_free(err);
				babe_free(file);
				bad = 1;
				continue;
			}
			CHECK(dw == w && dh == h, "size");
			long long sum = 0;
			for (int y = 0; y < dh && dw == w && dh == h; y++)
				for (int x = 0; x < 4 * w; x++) {
					int d = out[y * 4 * w + x] - pic[y * stride + x];
					sum += (long long)d * d;
				}
			printf("%s q%d: %lu bytes, mse %.2f\n", names[m], qs[i], (unsigned long)size, (double)sum / (4.0 * w * h));
			if (qs[i] == 100 && m != BABE_TEXT)
				CHECK(sum == 0, "q100 is not exact");
			for (size_t k = 0; k < size; k += size / 40 + 1) {
				uint8_t *o = NULL;
				char *e = NULL;
				int a, b;
				CHECK(babe_decode(file, k, &o, &a, &b, &e) || o, "no picture and no error");
				babe_free(o);
				babe_free(e);
			}
			babe_free(file);
			babe_free(out);
		}
	uint8_t *out = NULL;
	size_t n;
	int a, b;
	char *err = NULL;
	CHECK(babe_encode(pic, w, h, stride, 9, 50, 0, &out, &n, &err) && err, "mode 9 taken");
	babe_free(err);
	CHECK(babe_encode(pic, 0, h, 0, 0, 50, 0, &out, &n, &err) && err, "width 0 taken");
	babe_free(err);
	CHECK(babe_encode(NULL, w, h, 0, 0, 50, 0, &out, &n, NULL), "NULL taken");
	CHECK(babe_decode((const uint8_t *)"junkjunkjunk", 12, &out, &a, &b, &err) && err, "junk taken");
	babe_free(err);
	babe_free(NULL);
	free(pic);
	printf("version %s: %s\n", babe_version(), bad ? "FAILED" : "ok");
	return bad;
}
