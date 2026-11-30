/* Babe: an image codec (split, block, text) as a C library.
 *
 * Pixels are 8-bit RGBA, rows from the top, stride bytes apart (0: 4*width).
 * Every call is safe from several threads; split and block pictures are
 * coded one at a time, a picture's own work uses several cores.
 * The Go runtime starts in the process when the library is loaded; do not
 * use the library in a child after fork() without exec().
 * Licence: AGPL-3.0 or commercial, see LICENSE and COMMERCIAL.md. */
#ifndef BABE_H
#define BABE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BABE_BLOCK 0 /* the fastest */
#define BABE_SPLIT 1 /* the most compact */
#define BABE_TEXT 2  /* text cells, the smallest */

/* Codes a picture. quality is 0-100; 100 is lossless in split and block (an
 * opaque picture). grey != 0: no colour (split and block).
 * Returns 0 and the file in *out (*out_size bytes; give it to babe_free), or
 * not 0 and, if err is not NULL, a message in *err (give it to babe_free). */
int babe_encode(const uint8_t *rgba, int width, int height, int stride,
                int mode, int quality, int grey,
                uint8_t **out, size_t *out_size, char **err);

/* Decodes a file of any mode into RGBA, stride 4*width. Returns as
 * babe_encode does; give *rgba to babe_free. */
int babe_decode(const uint8_t *data, size_t size,
                uint8_t **rgba, int *width, int *height, char **err);

/* Frees what babe_encode and babe_decode gave. NULL is fine. */
void babe_free(void *p);

/* The library's version, a constant string (not to be freed). */
const char *babe_version(void);

#ifdef __cplusplus
}
#endif

#endif
