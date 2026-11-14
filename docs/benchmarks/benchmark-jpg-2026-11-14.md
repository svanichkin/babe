# benchmark.jpg: BABE, HEIC and JPEG

Measured 2026-11-14 on darwin/arm64 (Apple M3, 8 cores), go1.27.3,
libheif 1.23.7 (x265 4.3, libde265 1.1.3), libjpeg-turbo 3.2.1.

## Method

Source: `benchmark.jpg`, 5152×7728 (39.8 Mpixels), itself a JPEG (saved at
about q90, judging by JPEG's PSNR jump between q85 and q90). It is decoded
once to RGB (`djpeg` to PPM); every codec gets the same RGB pixels in
memory and returns RGB pixels in memory. Only encoding (pixels to bytes)
and decoding (bytes to pixels) are timed; no file I/O or process start.

- BABE -smooth: `classic.Encoder` with the command line's `-smooth` settings, parallel.
- BABE classic: `classic.Encoder` defaults (the command line without `-smooth`), parallel.
- HEIC: libheif with the x265 encoder, lossy quality q, 4:2:0 (default); multithreaded.
- JPEG: TurboJPEG API, 4:2:0, optimized Huffman tables; single thread.

PSNR is over RGB against the decoded source. Curves are one run per point;
timings on this machine vary by about 30% between runs.

## Curves (one run per point)

### BABE

| q | bytes | encode, s | decode, s | PSNR, dB |
|---:|---:|---:|---:|---:|
| 0 | 13155 | 0.390 | 0.187 | 22.42 |
| 3 | 19735 | 0.358 | 0.178 | 22.70 |
| 6 | 29421 | 0.455 | 0.196 | 22.85 |
| 10 | 50634 | 0.532 | 0.205 | 22.98 |
| 15 | 93555 | 0.618 | 0.233 | 23.76 |
| 20 | 122827 | 0.738 | 0.233 | 23.84 |
| 30 | 233423 | 1.090 | 0.459 | 24.00 |
| 40 | 528651 | 1.804 | 0.563 | 24.24 |
| 50 | 2756717 | 3.292 | 0.939 | 25.50 |
| 60 | 7636180 | 4.717 | 1.242 | 27.25 |
| 70 | 14961261 | 6.190 | 2.342 | 29.92 |
| 80 | 22369518 | 6.700 | 3.135 | 33.70 |
| 90 | 28949799 | 7.689 | 3.893 | 38.54 |
| 99 | 32636402 | 9.466 | 6.245 | 41.40 |

### HEIC

| q | bytes | encode, s | decode, s | PSNR, dB |
|---:|---:|---:|---:|---:|
| 0 | 35289 | 5.723 | 0.351 | 24.44 |
| 5 | 55541 | 4.835 | 0.379 | 24.70 |
| 10 | 76330 | 4.206 | 0.283 | 24.86 |
| 20 | 170599 | 5.632 | 0.392 | 25.12 |
| 30 | 4179596 | 11.222 | 1.336 | 28.65 |
| 40 | 8886754 | 12.688 | 1.523 | 34.66 |
| 50 | 12461939 | 15.357 | 1.766 | 39.34 |
| 60 | 15728540 | 16.557 | 1.862 | 43.54 |
| 70 | 19855767 | 16.429 | 1.819 | 46.81 |
| 80 | 25261097 | 16.062 | 1.939 | 49.53 |
| 90 | 33000204 | 16.326 | 2.248 | 52.09 |
| 100 | 35535762 | 15.773 | 2.469 | 52.81 |

### JPEG

| q | bytes | encode, s | decode, s | PSNR, dB |
|---:|---:|---:|---:|---:|
| 1 | 284506 | 0.109 | 0.034 | 21.41 |
| 3 | 292310 | 0.097 | 0.033 | 21.44 |
| 5 | 335695 | 0.099 | 0.034 | 23.04 |
| 8 | 445683 | 0.101 | 0.036 | 24.39 |
| 10 | 589028 | 0.105 | 0.041 | 24.74 |
| 15 | 1169172 | 0.118 | 0.047 | 25.28 |
| 20 | 1817116 | 0.131 | 0.053 | 25.74 |
| 30 | 3024194 | 0.152 | 0.065 | 26.38 |
| 40 | 4212823 | 0.173 | 0.077 | 26.88 |
| 50 | 4734679 | 0.177 | 0.080 | 27.33 |
| 60 | 6849077 | 0.207 | 0.097 | 28.04 |
| 70 | 7563705 | 0.221 | 0.098 | 29.04 |
| 80 | 12918660 | 0.305 | 0.139 | 31.17 |
| 85 | 14233469 | 0.324 | 0.148 | 36.62 |
| 90 | 16212722 | 0.334 | 0.147 | 45.97 |
| 95 | 19546038 | 0.350 | 0.151 | 47.22 |
| 98 | 22757902 | 0.362 | 0.154 | 51.23 |
| 100 | 28049628 | 0.419 | 0.180 | 55.02 |

## Equal PSNR (interpolated between curve points)

| PSNR | BABE q / size / encode / decode | HEIC q / size / encode / decode | JPEG q / size / encode / decode |
|---|---|---|---|
| 24.5 dB | q42 / 743 KB / 2.1 s / 0.64 s | q1 / 39 KB / 5.5 s / 0.36 s | q9 / 487 KB / 0.10 s / 0.04 s |
| 27 dB | q59 / 6.6 MB / 4.5 s / 1.2 s | q25 / 0.94 MB / 8.6 s / 0.89 s | q43 / 4.3 MB / 0.17 s / 0.08 s |
| 30 dB | q70 / 15.1 MB / 6.2 s / 2.4 s | q32 / 5.0 MB / 11.6 s / 1.4 s | q75 / 9.6 MB / 0.26 s / 0.12 s |
| 34 dB | q81 / 22.7 MB / 6.8 s / 3.2 s | q39 / 8.2 MB / 12.5 s / 1.5 s | q83 / 13.6 MB / 0.31 s / 0.14 s |
| 38 dB | q89 / 28.1 MB / 7.6 s / 3.8 s | q47 / 11.3 MB / 14.6 s / 1.7 s | q86 / 14.5 MB / 0.33 s / 0.15 s |
| 41 dB | q98 / 32.1 MB / 9.2 s / 5.9 s | q54 / 13.7 MB / 15.8 s / 1.8 s | q87 / 15.1 MB / 0.33 s / 0.15 s |

HEIC does not go below 24.4 dB; there BABE q0 gives 22.4 dB in 13 KB, JPEG
needs about 300 KB for the same PSNR.

## Luma SSIM

SSIM as in the BABE experiments: luma (0.299 R + 0.587 G + 0.114 B), 8×8
windows at a 4 pixel step, no Gaussian weighting. Same encodings as the
PSNR curves (the byte counts match exactly).

| q | BABE bytes | BABE SSIM | HEIC bytes | HEIC SSIM | JPEG bytes | JPEG SSIM |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 13155 | 0.21902 | 35289 | 0.27133 |  |  |
| 1 |  |  |  |  | 284506 | 0.25801 |
| 3 | 19735 | 0.22627 |  |  | 292310 | 0.26333 |
| 5 |  |  | 55541 | 0.27934 | 335695 | 0.28498 |
| 6 | 29421 | 0.23278 |  |  |  |  |
| 8 |  |  |  |  | 445683 | 0.31558 |
| 10 | 50634 | 0.23999 | 76330 | 0.28496 | 589028 | 0.34887 |
| 15 | 93555 | 0.24585 |  |  | 1169172 | 0.44273 |
| 20 | 122827 | 0.24805 | 170599 | 0.30230 | 1817116 | 0.51526 |
| 30 | 233423 | 0.25590 | 4179596 | 0.79329 | 3024194 | 0.60582 |
| 40 | 528651 | 0.27978 | 8886754 | 0.95936 | 4212823 | 0.67675 |
| 50 | 2756717 | 0.45013 | 12461939 | 0.98748 | 4734679 | 0.68396 |
| 60 | 7636180 | 0.65427 | 15728540 | 0.99586 | 6849077 | 0.78901 |
| 70 | 14961261 | 0.83614 | 19855767 | 0.99841 | 7563705 | 0.80586 |
| 80 | 22369518 | 0.93929 | 25261097 | 0.99930 | 12918660 | 0.92210 |
| 85 |  |  |  |  | 14233469 | 0.97335 |
| 90 | 28949799 | 0.98373 | 33000204 | 0.99984 | 16212722 | 0.99670 |
| 95 |  |  |  |  | 19546038 | 0.99760 |
| 98 |  |  |  |  | 22757902 | 0.99921 |
| 99 | 32636402 | 0.99371 |  |  |  |  |
| 100 |  |  | 35535762 | 0.99991 | 28049628 | 0.99983 |

### Equal SSIM (interpolated)

| SSIM | BABE q / size / encode / decode | HEIC q / size / encode / decode | JPEG q / size / encode / decode |
|---|---|---|---|
| 0.28 | q40 / 530 KB / 1.46 s / 0.48 s | q6 / 58 KB / 2.60 s / 0.23 s | q5 / 325 KB / 0.09 s / 0.03 s |
| 0.35 | q44 / 1.0 MB / 1.89 s / 0.66 s | q21 / 233 KB / 4.80 s / 0.42 s | q10 / 594 KB / 0.11 s / 0.04 s |
| 0.50 | q52 / 3.5 MB / 2.75 s / 1.02 s | q24 / 618 KB / 6.11 s / 0.73 s | q19 / 1.7 MB / 0.12 s / 0.05 s |
| 0.70 | q63 / 9.0 MB / 4.15 s / 1.48 s | q28 / 2.3 MB / 7.85 s / 1.15 s | q52 / 5.0 MB / 0.18 s / 0.10 s |
| 0.85 | q71 / 15.8 MB / 6.08 s / 2.17 s | q33 / 5.4 MB / 9.57 s / 1.41 s | q74 / 9.3 MB / 0.24 s / 0.11 s |
| 0.95 | q82 / 23.8 MB / 6.62 s / 3.52 s | q39 / 8.5 MB / 11.17 s / 1.51 s | q83 / 13.6 MB / 0.30 s / 0.14 s |
| 0.98 | q89 / 28.3 MB / 6.79 s / 4.04 s | q47 / 11.4 MB / 12.03 s / 1.73 s | q86 / 14.8 MB / 0.31 s / 0.14 s |
| 0.99 | q96 / 31.2 MB / 9.27 s / 3.96 s | q53 / 13.4 MB / 12.50 s / 1.81 s | q89 / 15.6 MB / 0.32 s / 0.14 s |

Below SSIM 0.258 (JPEG's q1) and 0.271 (HEIC's q0) only BABE reaches:
0.219 at q0 in 13 KB. Above that BABE needs 2.3-9× HEIC's and 1.6-2× JPEG's
bytes at equal SSIM on this photo: its fine noise fills the 8×8 windows,
and BABE's smooth leaves do not code it (no residual coding).

## BABE classic (without -smooth)

| q | bytes | encode, s | decode, s | PSNR, dB | SSIM |
|---:|---:|---:|---:|---:|---:|
| 0 | 761577 | 0.146 | 0.116 | 23.17 | 0.37400 |
| 3 | 1588844 | 0.212 | 0.220 | 25.30 | 0.46670 |
| 6 | 5058452 | 0.304 | 0.240 | 28.21 | 0.78755 |
| 10 | 6554561 | 0.290 | 0.208 | 30.01 | 0.87097 |
| 15 | 7421184 | 0.258 | 0.143 | 29.97 | 0.87955 |
| 20 | 8524353 | 0.256 | 0.148 | 30.37 | 0.88007 |
| 30 | 10924076 | 0.299 | 0.174 | 30.73 | 0.88089 |
| 40 | 20292193 | 0.416 | 0.357 | 33.69 | 0.94595 |
| 50 | 21235539 | 0.388 | 0.372 | 33.94 | 0.95022 |
| 60 | 27198499 | 0.305 | 0.312 | 35.02 | 0.95983 |
| 70 | 37877245 | 0.349 | 0.440 | 43.44 | 0.99890 |
| 80 | 38039486 | 0.356 | 0.461 | 44.12 | 0.99976 |
| 90 | 40170952 | 0.365 | 0.467 | 44.58 | 0.99978 |
| 99 | 40930788 | 0.377 | 0.461 | 44.81 | 0.99979 |
| 100 | 43562768 | 0.472 | 0.460 | +Inf | 1.00000 |

q100 is lossless.

## All four at equal quality
### Equal luma SSIM (interpolated)

| SSIM | BABE -smooth q / size / enc / dec | BABE classic q / size / enc / dec | HEIC q / size / enc / dec | JPEG q / size / enc / dec |
|---|---|---|---|---|
| 0.28 | q40 / 530 KB / 1.46 s / 0.48 s | — | q6 / 58 KB / 2.60 s / 0.23 s | q5 / 325 KB / 0.09 s / 0.03 s |
| 0.35 | q44 / 1.0 MB / 1.89 s / 0.66 s | — | q21 / 233 KB / 4.80 s / 0.42 s | q10 / 594 KB / 0.11 s / 0.04 s |
| 0.50 | q52 / 3.5 MB / 2.75 s / 1.02 s | q3 / 1.8 MB / 0.22 s / 0.22 s | q24 / 618 KB / 6.11 s / 0.73 s | q19 / 1.7 MB / 0.12 s / 0.05 s |
| 0.70 | q63 / 9.0 MB / 4.15 s / 1.48 s | q5 / 3.7 MB / 0.28 s / 0.23 s | q28 / 2.3 MB / 7.85 s / 1.15 s | q52 / 5.0 MB / 0.18 s / 0.10 s |
| 0.85 | q71 / 15.8 MB / 6.08 s / 2.17 s | q9 / 6.1 MB / 0.29 s / 0.22 s | q33 / 5.4 MB / 9.57 s / 1.41 s | q74 / 9.3 MB / 0.24 s / 0.11 s |
| 0.95 | q82 / 23.8 MB / 6.62 s / 3.52 s | q49 / 21.2 MB / 0.39 s / 0.37 s | q39 / 8.5 MB / 11.17 s / 1.51 s | q83 / 13.6 MB / 0.30 s / 0.14 s |
| 0.98 | q89 / 28.3 MB / 6.79 s / 4.04 s | q65 / 32.3 MB / 0.33 s / 0.38 s | q47 / 11.4 MB / 12.03 s / 1.73 s | q86 / 14.8 MB / 0.31 s / 0.14 s |
| 0.99 | q96 / 31.2 MB / 9.27 s / 3.96 s | q68 / 35.1 MB / 0.34 s / 0.41 s | q53 / 13.4 MB / 12.50 s / 1.81 s | q89 / 15.6 MB / 0.32 s / 0.14 s |

### Equal RGB PSNR (interpolated)

| PSNR | BABE -smooth q / size / enc / dec | BABE classic q / size / enc / dec | HEIC q / size / enc / dec | JPEG q / size / enc / dec |
|---|---|---|---|---|
| 24.5 dB | q42 / 743 KB / 1.67 s / 0.57 s | q2 / 1.2 MB / 0.19 s / 0.18 s | q1 / 39 KB / 2.29 s / 0.22 s | q9 / 487 KB / 0.10 s / 0.04 s |
| 27.0 dB | q59 / 6.6 MB / 3.37 s / 1.26 s | q5 / 3.1 MB / 0.27 s / 0.23 s | q25 / 937 KB / 6.67 s / 0.87 s | q43 / 4.3 MB / 0.19 s / 0.08 s |
| 30.0 dB | q70 / 15.1 MB / 6.02 s / 2.02 s | q10 / 6.5 MB / 0.29 s / 0.21 s | q32 / 5.0 MB / 9.26 s / 1.39 s | q75 / 9.6 MB / 0.25 s / 0.11 s |
| 34.0 dB | q81 / 22.7 MB / 6.58 s / 3.39 s | q51 / 21.5 MB / 0.38 s / 0.37 s | q39 / 8.2 MB / 11.03 s / 1.50 s | q83 / 13.6 MB / 0.30 s / 0.14 s |
| 38.0 dB | q89 / 28.1 MB / 6.78 s / 4.02 s | q64 / 30.6 MB / 0.32 s / 0.36 s | q47 / 11.3 MB / 12.01 s / 1.72 s | q86 / 14.5 MB / 0.31 s / 0.14 s |
| 41.0 dB | q98 / 32.1 MB / 10.18 s / 3.91 s | q67 / 34.4 MB / 0.34 s / 0.40 s | q54 / 13.7 MB / 12.56 s / 1.81 s | q87 / 15.1 MB / 0.31 s / 0.14 s |

Curves are reduced to their efficient points (the least bytes for each
quality) before interpolating; BABE classic is not monotone around q10-q30.

## Peak memory (whole process, best-of-3 runs, includes the source)

| q | BABE -smooth | HEIC | JPEG |
|---|---:|---:|---:|
| 0 (JPEG 1) | 1.5 GB | 0.86 GB | 0.35 GB |
| 80 | 4.0 GB | 1.1 GB | 0.36 GB |
| 99 (HEIC, JPEG 100) | 4.1 GB | 0.99 GB | 0.37 GB |

BABE classic at q50: 0.83 GB.

## Notes

- PSNR penalizes BABE's smooth blocks on this detailed, noisy photo: from
  q0 to q30 its PSNR only rises from 22.4 to 24.0 dB. HEIC and JPEG code
  the residual texture; BABE has no residual coding yet.
- The source being a JPEG favours JPEG re-encoding at high quality.
- BABE from RGB input (as here) measured 41.4 dB at q99, from the JPEG's
  own YCbCr 43.0 dB: the RGB input path loses precision (open issue).
