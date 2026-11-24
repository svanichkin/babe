# netsum.py SCENARIO: the mean of netsim.sh's totals lines (BabeCam -netsim) on stdin.
import sys, re
v = [list(map(float, re.findall(r"[-\d.]+", l)[:5])) for l in sys.stdin]
m = [sum(x[i] for x in v) / len(v) for i in range(5)]
runs = " ".join(f"{x[2]:.1f}" for x in v)
print(f"{sys.argv[1]}: {m[0]:6.0f} kbit/s, sent {m[1]:5.1f}%, frozen {m[2]:5.1f}%, behind {m[3]:.2f} s, PSNR {m[4]:.2f} dB  ({len(v)} runs, frozen by run: {runs})")
