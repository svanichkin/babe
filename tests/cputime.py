#!/usr/bin/env python3
"""Babe's video and ffmpeg's codecs timed the same way: each coder a process
reading raw 4:2:0 frames and writing a stream, each decoder one reading the
stream and writing raw frames (Babe through tests/cmd/babepipe, the others
through ffmpeg, set as cmd/videocurves sets them, one thread); a process's
CPU time (user and system) less that of the same program copying the raw
frames, the least of RUNS runs (default 5). Bytes a frame, luma PSNR, ms a
frame to code and to decode.

    python3 tests/cputime.py in.yuv W H [Q ...]

Ask before running (it is a timing).
"""
import os, math, subprocess, sys, tempfile

RUNS = int(os.environ.get("RUNS", "5"))
src, W, H = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
QS = [int(q) for q in sys.argv[4:]] or [0, 10, 20, 30, 40, 50, 60, 70, 80, 90]
PIPE = os.environ.get("BABEPIPE", "tests/bin/new/babepipe")
FS = W * H + 2 * ((W + 1) // 2) * ((H + 1) // 2)
N = os.path.getsize(src) // FS
GOP = "300"


def cpu(cmd):
    """The process's CPU seconds (it must succeed)."""
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    _, status, ru = os.wait4(p.pid, 0)
    err = p.stderr.read().decode()
    if status != 0:
        sys.exit(f"{cmd[0]} failed: {err}")
    return ru.ru_utime + ru.ru_stime


def least(cmd):
    return min(cpu(cmd) for _ in range(RUNS))


def crf(q, hi):
    return str(round(hi * (100 - q) / 100))


FF = {
    "x264": ("h264", lambda q: ["-c:v", "libx264", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", GOP, "-threads", "1"]),
    "x265": ("hevc", lambda q: ["-c:v", "libx265", "-preset", "veryfast", "-tune", "zerolatency", "-crf", crf(q, 51), "-g", GOP,
                                "-x265-params", "log-level=none:pools=1:frame-threads=1"]),
    "VP9": ("ivf", lambda q: ["-c:v", "libvpx-vp9", "-deadline", "realtime", "-cpu-used", "8", "-lag-in-frames", "0",
                              "-crf", crf(q, 63), "-b:v", "0", "-g", GOP, "-threads", "1"]),
    "AV1": ("ivf", lambda q: ["-c:v", "libsvtav1", "-preset", "10", "-crf", str(1 + round(62 * (100 - q) / 100)), "-g", GOP,
                              "-svtav1-params", "pred-struct=1:rtc=1:svt-log-level=1:lp=1"]),
}
RAW = ["-f", "rawvideo", "-pix_fmt", "yuv420p", "-s", f"{W}x{H}", "-r", "30"]
FFB = ["ffmpeg", "-hide_banner", "-nostats", "-loglevel", "error", "-y"]


def psnr(path):
    a, b = open(src, "rb").read(), open(path, "rb").read()
    total = 0.0
    for i in range(N):
        x, y = a[i * FS:i * FS + W * H], b[i * FS:i * FS + W * H]
        se = sum((p - q) * (p - q) for p, q in zip(x, y))
        total += 99.0 if se == 0 else 10 * math.log10(255 * 255 * W * H / se)
    return total / N


with tempfile.TemporaryDirectory() as tmp:
    dec = os.path.join(tmp, "dec.yuv")
    base_ff = least(FFB + RAW + ["-i", src, "-c:v", "rawvideo", "-f", "rawvideo", dec])
    base_babe = least([PIPE, "copy", f"{W}x{H}", src, dec])
    print(f"{N} frames {W}x{H}; copying the raw frames: ffmpeg {1000 * base_ff / N:.3f}, babepipe {1000 * base_babe / N:.3f} ms a frame")
    print("codec,q,bytes,kbits,psnr,enc_ms,dec_ms")
    for name in ["Babe split", "Babe block"]:
        kind = name.split()[1]
        for q in QS:
            st = os.path.join(tmp, "s.babe")
            te = least([PIPE, "enc", kind, str(q), f"{W}x{H}", src, st])
            td = least([PIPE, "dec", kind, st, dec])
            size = (os.path.getsize(st) - 4 * N) / N
            print(f"{name},{q},{size:.0f},{size * 8 * 30 / 1000:.1f},{psnr(dec):.2f},"
                  f"{1000 * max(0, te - base_babe) / N:.3f},{1000 * max(0, td - base_babe) / N:.3f}", flush=True)
    for name, (fmt, opts) in FF.items():
        for q in QS:
            st = os.path.join(tmp, "s." + fmt)
            te = least(FFB + RAW + ["-i", src, "-bf", "0"] + opts(q) + ["-f", fmt, st])
            td = least(FFB + ["-threads", "1", "-i", st, "-f", "rawvideo", "-pix_fmt", "yuv420p", dec])
            size = os.path.getsize(st)
            if fmt == "ivf":
                size -= 32 + 12 * N  # the file's header and a frame's
            size /= N
            print(f"{name},{q},{size:.0f},{size * 8 * 30 / 1000:.1f},{psnr(dec):.2f},"
                  f"{1000 * max(0, te - base_ff) / N:.3f},{1000 * max(0, td - base_ff) / N:.3f}", flush=True)
