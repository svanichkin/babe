// A simulated path between two peers of a call, as BabeCam's (and Babe's
// own in cmd/babewasm, net_network.go): one way it carries the video's
// datagrams through a link of limited rate and its queue, loses packets in
// bursts and delays them by half the round trip plus up to 50 ms more; the
// other way it carries the receiver's messages, delayed the same. Each
// scenario says how the path goes over time, repeating. Times in ms.

const jitter = 50; // up to this much more one way
const queueMost = 1000; // the link's queue drops a packet that would wait longer
const frag = 1400; // IP fragment: a datagram is lost when one of its fragments is
export const header = 28; // IP and UDP

// switchPing is the round trip t ms after the path switched to another: up to
// 6 s within a second, then back down to about 200 ms over some 15 s.
function switchPing(t) {
  const base = 200, peak = 6000;
  if (t < 1000) return base + (peak - base) * (t / 1000);
  return base + (peak - base) * Math.exp(-(t - 1000) / 4000);
}

// The scenarios, in BabeCam's order (Babe's own path takes the same index).
export const scenarios = [
  { label: 'None: frames go straight' },
  { label: 'Losses 3% in bursts', at: () => ({ ping: 100, loss: 0.03, burst: 3, what: 'losses 3% in bursts' }) },
  {
    label: 'The link narrows (30 s, round)',
    at: (t) => (t % 30000 >= 20000 ? { ping: 100, rate: 150, what: 'the link narrowed to 150 kbit/s' } : { ping: 100, rate: 1000, what: 'link 1000 kbit/s' }),
  },
  {
    label: 'Path switch, ping up to 6 s (40 s, round)',
    at: (t) => {
      t %= 40000;
      if (t < 20000) return { ping: 200, what: 'the path stands' };
      if (t < 21000) return { ping: 200, down: true, what: 'outage: the path changes' };
      return { ping: switchPing(t - 21000), what: 'a new path' };
    },
  },
  {
    label: 'All together (60 s, round)',
    at: (t) => {
      const s = { ping: 150, rate: 1000, loss: 0.01, burst: 2, what: 'losses 1%' };
      t %= 60000;
      if (t >= 15000 && t < 27000) Object.assign(s, { rate: 150, what: 'the link narrowed to 150 kbit/s, losses 1%' });
      else if (t >= 30000 && t < 31000) Object.assign(s, { down: true, what: 'outage: the path changes' });
      else if (t >= 31000 && t < 45000) Object.assign(s, { ping: switchPing(t - 31000), what: 'a new path, losses 1%' });
      else if (t >= 45000 && t < 55000) Object.assign(s, { loss: 0.05, burst: 3, what: 'losses 5% in bursts' });
      return s;
    },
  },
  {
    label: 'All at once, heavy (30 s, round)',
    at: (t) => {
      const s = { ping: 200, rate: 300, loss: 0.03, burst: 3, what: '300 kbit/s, losses 3% in bursts' };
      t %= 30000;
      if (t >= 5000 && t < 12000) Object.assign(s, { rate: 100, what: '100 kbit/s, losses 3% in bursts' });
      if (t >= 15000 && t < 16000) Object.assign(s, { down: true, what: 'outage: the path changes' });
      else if (t >= 16000) Object.assign(s, { ping: switchPing(t - 16000), what: `a new path, ${s.what}` });
      return s;
    },
  },
];

// rng is a small seeded generator: the same draws each run.
function rng(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class Path {
  constructor(sc) {
    this.sc = scenarios[sc];
    this.start = performance.now();
    this.rand = rng(1);
    this.bad = false; // the loss model's bad state (Gilbert)
    this.linkFree = 0; // when the link has sent what it holds
  }

  now() { return performance.now() - this.start; }

  state(t) { return this.sc.at(t); }

  oneWay(s) { return s.ping / 2 + this.rand() * jitter; }

  // lose says whether the next packet is lost: the bad state loses every
  // packet, its mean stay burst packets, the long-run rate s.loss.
  lose(s) {
    if (!s.loss) { this.bad = false; return false; }
    const toGood = 1 / Math.max(1, s.burst || 1);
    const toBad = (s.loss * toGood) / (1 - s.loss);
    this.bad = this.bad ? this.rand() >= toGood : this.rand() < toBad;
    return this.bad;
  }

  // send puts a datagram of n bytes on the way at t: when it arrives, or
  // null when a fragment is lost (or dropped by the queue).
  send(t, n) {
    const s = this.state(t);
    const size = n + header;
    let ok = !s.down, arrive = 0;
    for (let off = 0; off < size; off += frag) {
      const part = Math.min(frag, size - off);
      let depart = t;
      if (s.rate) {
        const start = Math.max(t, this.linkFree);
        if (start - t > queueMost) { ok = false; continue; }
        depart = start + (part * 8) / s.rate; // kbit/s: bits per ms
        this.linkFree = depart;
      }
      if (this.lose(s)) ok = false;
      arrive = Math.max(arrive, depart + this.oneWay(s));
    }
    return ok ? arrive : null;
  }

  // back is when a message the receiver sends at t reaches the sender, null
  // when it is lost.
  back(t) {
    const s = this.state(t);
    if (s.down || this.lose(s)) return null;
    return t + this.oneWay(s);
  }

  // line is the path now and how far the picture shown is behind.
  line(behind) {
    const s = this.state(this.now());
    const link = s.down ? 'outage' : s.rate ? `link ${s.rate} kbit/s` : 'link unlimited';
    const b = behind === undefined ? '—' : `${(behind / 1000).toFixed(2)} s`;
    return `${s.what}: ping ${Math.round(s.ping)} ms ±${jitter}, ${link} · the picture ${b} behind`;
  }
}
