#!/usr/bin/env python3
"""Compare the pre-2.0 and 2.0 mocap pipelines on one recording.

Inputs: the record.sh bag (both drivers, same Vicon frames) and the replay.sh
output (each pipeline's estimators). The two drivers convert the same SDK
values, so the same Vicon frame gives a bit-identical pose in both streams:
frames are matched on the robot body's pose (the old driver's frame_number is
its own counter, not Vicon's).

Usage: analyze.py <record_bag> <replay_dir> [-o report_dir]
"""

import argparse
import math
import pathlib
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in types]
    if missing:
        sys.exit(f'{path}: topics not in the bag: {missing}')
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    classes = {t: get_message(types[t]) for t in topics}
    while reader.has_next():
        topic, data, recv_ns = reader.read_next()
        yield topic, deserialize_message(data, classes[topic]), recv_ns


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def pose_key(p, nd=9):
    return (round(p.position.x, nd), round(p.position.y, nd), round(p.position.z, nd),
            round(p.orientation.x, nd), round(p.orientation.y, nd),
            round(p.orientation.z, nd), round(p.orientation.w, nd))


def zero_pose(p):
    return not any((p.position.x, p.position.y, p.position.z, p.orientation.x,
                    p.orientation.y, p.orientation.z, p.orientation.w))


def short_name(name):  # old driver: "Subject.Segment"; 2.0: "Subject"
    return name.split('.')[0]


def ms(x):
    return f'{1e3 * x:.2f}'


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float('nan')


# ---------------------------------------------------------------- driver level

def load_driver(bag, body):
    """Per stream: list of frames (stamp, recv, frame_number, valid, key, body names)."""
    out = {'old': [], 'new': []}
    for topic, msg, recv in read_bag(bag, ['/rigid_bodies', '/v2/rigid_bodies']):
        v = 'old' if topic == '/rigid_bodies' else 'new'
        bodies = msg.rigidbodies if v == 'old' else msg.rigid_bodies
        rb = None
        for b in bodies:
            name = b.rigid_body_name if v == 'old' else b.name
            if short_name(name) == body:
                rb = b
        valid = rb is not None and (not zero_pose(rb.pose) if v == 'old' else rb.tracking_valid)
        out[v].append({
            'stamp': stamp_s(msg.header), 'recv': recv * 1e-9, 'fn': msg.frame_number,
            'present': rb is not None, 'valid': valid,
            'key': pose_key(rb.pose) if valid else None,
            'names': sorted(short_name(b.rigid_body_name if v == 'old' else b.name)
                            for b in bodies),
            'invalid_at_origin': rb is not None and not valid and not zero_pose(rb.pose)
            and abs(rb.pose.position.x) + abs(rb.pose.position.y) < 1e-9,
        })
    return out


def driver_report(frames, lines):
    o, n = frames['old'], frames['new']
    if not o or not n:
        sys.exit('record bag has no frames from one of the drivers')
    rows = []

    def row(label, a, b):
        rows.append(f'| {label} | {a} | {b} |')

    def dups(fr):
        c, prev = 0, None
        for f in fr:
            if f['valid'] and prev is not None and f['key'] == prev:
                c += 1
            prev = f['key'] if f['valid'] else None
        return c

    for v, fr in (('old', o), ('new', n)):
        st = np.array([f['stamp'] for f in fr])
        fr_rate = (len(st) - 1) / (st[-1] - st[0]) if len(st) > 1 else float('nan')
        frames[v + '_rate'] = fr_rate
    row('frames', len(o), len(n))
    row('rate from stamps [Hz]', f"{frames['old_rate']:.2f}", f"{frames['new_rate']:.2f}")
    row('robot body tracked / untracked / absent',
        f"{sum(f['valid'] for f in o)} / {sum(f['present'] and not f['valid'] for f in o)} / "
        f"{sum(not f['present'] for f in o)}",
        f"{sum(f['valid'] for f in n)} / {sum(f['present'] and not f['valid'] for f in n)} / "
        f"{sum(not f['present'] for f in n)}")
    row('repeated frame (bit-identical pose to previous)', dups(o), dups(n))
    fns = np.array([f['fn'] for f in n], dtype=np.int64)
    d = np.diff(fns)
    row('Vicon frames dropped (2.0 frame numbers)', 'not observable',
        f'{int(np.clip(d - 1, 0, None).sum())} ({int((d <= 0).sum())} non-increasing)')
    row('body names', ', '.join(o[-1]['names']), ', '.join(n[-1]['names']))

    # Match frames on the robot pose.
    new_by_key = {}
    for f in n:
        if f['valid'] and f['key'] not in new_by_key:
            new_by_key[f['key']] = f
    seen, match = set(), []
    for f in o:
        if f['valid'] and f['key'] in new_by_key and f['key'] not in seen:
            seen.add(f['key'])
            match.append((f, new_by_key[f['key']]))
    n_valid_old = sum(f['valid'] for f in o)
    row('frames matched old <-> 2.0', f'{len(match)} of {n_valid_old} tracked', '')
    timing = {}
    if len(match) > 10:
        fn = np.array([m[1]['fn'] for m in match], dtype=float)
        so = np.array([m[0]['stamp'] for m in match])
        sn = np.array([m[1]['stamp'] for m in match])
        ro = np.array([m[0]['recv'] for m in match])
        rn = np.array([m[1]['recv'] for m in match])
        off = sn - so
        row('stamp offset 2.0 - old [ms] median (p5, p95)',
            f'{ms(np.median(off))} ({ms(pct(off, 5))}, {ms(pct(off, 95))})', '')
        for v, s, r in (('old', so, ro), ('new', sn, rn)):
            # Ideal stamps are linear in the Vicon frame number; the residual is
            # the stamp's timing error (jitter) relative to the camera clock.
            a, b = np.polyfit(fn, s, 1)
            res = s - (a * fn + b)
            timing[v] = dict(res=res, fn=fn, slope=a, delay=r - s)
        row('stamp jitter vs Vicon frame clock [ms] std', ms(timing['old']['res'].std()),
            ms(timing['new']['res'].std()))
        row('  p99 / max abs [ms]',
            f"{ms(pct(abs(timing['old']['res']), 99))} / {ms(abs(timing['old']['res']).max())}",
            f"{ms(pct(abs(timing['new']['res']), 99))} / {ms(abs(timing['new']['res']).max())}")
        row('Vicon rate from the fit [Hz]', f"{1 / timing['old']['slope']:.2f}",
            f"{1 / timing['new']['slope']:.2f}")
        row('recorder receive - stamp [ms] median (p99)',
            f"{ms(np.median(timing['old']['delay']))} ({ms(pct(timing['old']['delay'], 99))})",
            f"{ms(np.median(timing['new']['delay']))} ({ms(pct(timing['new']['delay'], 99))})")
        timing['offset'] = off
    lines += ['## Drivers (record bag)', '', '| | old | 2.0 |', '|---|---|---|'] + rows + ['']
    return timing


# ------------------------------------------------------------- estimator level

def load_estimators(replay_dir):
    est = {}
    for v in ('old', 'new'):
        odom = {'/vicon/odom': [], '/vicon/odom_filtered': []}
        people = {}
        for topic, msg, _ in read_bag(pathlib.Path(replay_dir) / v,
                                      ['/vicon/odom', '/vicon/odom_filtered', '/vicon/people']):
            if topic == '/vicon/people':
                for p in msg.people:
                    people.setdefault(short_name(p.name), []).append((
                        stamp_s(msg.header), p.position.x, p.position.y,
                        p.velocity.x, p.velocity.y))
            else:
                p, t = msg.pose.pose.position, msg.twist.twist
                q = msg.pose.pose.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                odom[topic].append((stamp_s(msg.header), p.x, p.y, t.linear.x, t.linear.y,
                                    t.angular.z, yaw))
        est[v] = {'odom': {k: np.array(x).reshape(-1, 7) for k, x in odom.items()},
                  'people': {k: np.array(x) for k, x in people.items()}}
    return est


def stationary_mask(t, x, y, yaw=None, half_window=0.1, thresh=0.01, yaw_thresh=0.02):
    """True where the position moves < thresh m/s and, if given, the heading
    turns < yaw_thresh rad/s over +-half_window s (a turn in place is motion)."""
    if len(t) < 3:
        return np.zeros(len(t), bool)
    lo = np.searchsorted(t, t - half_window)
    hi = np.clip(np.searchsorted(t, t + half_window), 0, len(t) - 1)
    dt = t[hi] - t[lo]
    with np.errstate(invalid='ignore', divide='ignore'):
        v = np.hypot(x[hi] - x[lo], y[hi] - y[lo]) / np.where(dt > 0, dt, np.nan)
        if yaw is not None:
            dyaw = np.abs(np.angle(np.exp(1j * (yaw[hi] - yaw[lo]))))
            v = np.where(dyaw / np.where(dt > 0, dt, np.nan) < yaw_thresh, v, np.inf)
    # A held sample (the node repeating the last pose during an occlusion) is
    # not a stationary target: its velocity is the filter's, not a measurement.
    held = np.r_[False, (np.diff(x) == 0) & (np.diff(y) == 0)]
    return (v < thresh) & ~held


def roughness(t, s, nominal_dt):
    """RMS of the second difference over runs without gaps (high-frequency noise)."""
    if len(s) < 3:
        return float('nan')
    d2 = s[2:] - 2 * s[1:-1] + s[:-2]
    ok = ((t[2:] - t[:-2]) < 3 * nominal_dt) & np.isfinite(d2)
    return float(np.sqrt(np.mean(d2[ok] ** 2))) if ok.any() else float('nan')


def max_speed_jump(t, x, y):
    if len(t) < 2:
        return float('nan')
    dt = np.diff(t)
    step = np.hypot(np.diff(x), np.diff(y))
    ok = dt > 0  # repeated stamps (same frame twice) have no speed
    return float(np.max(step[ok] / dt[ok])) if ok.any() else float('nan')


def near(x, y, px, py, tol=0.05, jump=0.2):
    """Jumps to the mocap origin: a sample within tol of it while the previous
    one was more than jump away (an untracked body taken as a pose). A body
    that really drives through the origin arrives there smoothly."""
    at = np.hypot(x - px, y - py) < tol
    prev_far = np.r_[False, np.hypot(np.diff(x), np.diff(y)) > jump]
    return int(np.sum(at & prev_far))


def span(a):
    return float(a[:, 0].max() - a[:, 0].min()) if len(a) > 1 else 0.0


def estimator_report(est, origin, lines, record_span):
    rows = ['| | old | 2.0 |', '|---|---|---|']

    def row(label, a, b):
        rows.append(f'| {label} | {a} | {b} |')

    # A replay that stopped early would bias every count below.
    cover = {}
    for v in ('old', 'new'):
        spans = [span(a) for a in est[v]['odom'].values()] + \
            [span(a) for a in est[v]['people'].values()]
        cover[v] = max(spans, default=0.0) / record_span[v] if record_span[v] > 0 else 0.0
    row('replay output spans this much of the recorded stream',
        f"{100 * cover['old']:.0f}%", f"{100 * cover['new']:.0f}%")
    for v in ('old', 'new'):
        if cover[v] < 0.95:
            print(f'WARNING: the {v} replay covers only {100 * cover[v]:.0f}% of the recording '
                  '(stopped early?): its counts are not comparable', file=sys.stderr)

    keys = {}
    for topic in ('/vicon/odom', '/vicon/odom_filtered'):
        o, n = est['old']['odom'][topic], est['new']['odom'][topic]
        row(f'**{topic}** messages', len(o), len(n))
        if not len(o) or not len(n):
            continue
        dt_nom = float(np.median(np.diff(n[:, 0])))
        for v, a in (('old', o), ('new', n)):
            a = a[np.argsort(a[:, 0])]
            if v == 'old':
                o = a
            else:
                n = a
        # Stationary windows from the (shared) positions of the 2.0 stream.
        m_new = stationary_mask(n[:, 0], n[:, 1], n[:, 2], n[:, 6])
        key_n = {(round(r[1], 6), round(r[2], 6)): i for i, r in enumerate(n)}
        m_old = np.array([m_new[key_n[(round(r[1], 6), round(r[2], 6))]]
                          if (round(r[1], 6), round(r[2], 6)) in key_n else False for r in o])
        # Stationary statistics on the SAME frames (present in both outputs and
        # stationary): each stream drops different frames, and a frame after a
        # drop is much noisier, so unpaired sets are not comparable.
        pr = [(i, key_n[(round(r[1], 6), round(r[2], 6))]) for i, r in enumerate(o)
              if (round(r[1], 6), round(r[2], 6)) in key_n]
        pr = np.array([(i, j) for i, j in pr if m_new[j]], dtype=int).reshape(-1, 2)
        row('  samples stationary (paired: same frames in both)', len(pr), len(pr))
        for name, col in (('vx', 3), ('wz', 5)):
            so, sn = o[pr[:, 0], col], n[pr[:, 1], col]
            row(f'  {name} stationary std / max abs',
                f'{so.std():.4f} / {np.abs(so).max():.4f}' if len(so) else '-',
                f'{sn.std():.4f} / {np.abs(sn).max():.4f}' if len(sn) else '-')
            row(f'  {name} roughness (RMS 2nd diff)', f'{roughness(o[:, 0], o[:, col], dt_nom):.5f}',
                f'{roughness(n[:, 0], n[:, col], dt_nom):.5f}')
        # Same Vicon frame in both outputs: identical map position.
        pairs = [(i, key_n[(round(r[1], 6), round(r[2], 6))]) for i, r in enumerate(o)
                 if (round(r[1], 6), round(r[2], 6)) in key_n]
        if pairs:
            io, inn = np.array(pairs).T
            dvx, dwz = o[io, 3] - n[inn, 3], o[io, 5] - n[inn, 5]
            row('  same frame: RMS / max abs diff vx', f'{np.sqrt(np.mean(dvx ** 2)):.4f} / '
                f'{np.abs(dvx).max():.4f}', f'{len(pairs)} frames')
            row('  same frame: RMS / max abs diff wz', f'{np.sqrt(np.mean(dwz ** 2)):.4f} / '
                f'{np.abs(dwz).max():.4f}', '')
            keys[topic] = (o, n, io, inn)
        row('  max position speed between messages [m/s]',
            f'{max_speed_jump(o[:, 0], o[:, 1], o[:, 2]):.2f}',
            f'{max_speed_jump(n[:, 0], n[:, 1], n[:, 2]):.2f}')
        row('  gaps > 0.1 s (occlusion holds)', int(np.sum(np.diff(o[:, 0]) > 0.1)),
            int(np.sum(np.diff(n[:, 0]) > 0.1)))
        row('  jumps to the mocap origin', near(o[:, 1], o[:, 2], *origin),
            near(n[:, 1], n[:, 2], *origin))

    names = sorted(set(est['old']['people']) | set(est['new']['people']))
    for name in names:
        po = est['old']['people'].get(name, np.zeros((0, 5)))
        pn = est['new']['people'].get(name, np.zeros((0, 5)))
        row(f'**person {name}** samples', len(po), len(pn))
        stats = []
        for a in (po, pn):
            if len(a) < 3:
                stats.append(('-', '-', '-', '-'))
                continue
            a = a[np.argsort(a[:, 0])]
            sp = np.hypot(a[:, 3], a[:, 4])
            m = stationary_mask(a[:, 0], a[:, 1], a[:, 2])
            dt_nom = float(np.median(np.diff(a[:, 0])))
            stats.append((f'{sp[m].std():.4f} / {sp[m].max():.4f}' if m.any() else '-',
                          f'{roughness(a[:, 0], sp, dt_nom):.5f}',
                          f'{max_speed_jump(a[:, 0], a[:, 1], a[:, 2]):.2f}',
                          near(a[:, 1], a[:, 2], *origin)))
        for i, label in enumerate(('  speed stationary std / max', '  speed roughness',
                                   '  max position speed between messages [m/s]',
                                   '  jumps to the mocap origin')):
            row(label, stats[0][i], stats[1][i])
    lines += ['## Estimators (replay, same filter parameters)', ''] + rows + [
        '',
        'Stationary samples: position < 1 cm/s and (robot) heading < 0.02 rad/s over '
        '+-0.1 s, excluding holds (a pose repeated during an occlusion). '
        '"Max position speed between messages" includes the jump when a held pose '
        'is released, about speed x occlusion time / one frame.', '']
    return keys


def plots(timing, keys, outdir):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return []
    files = []
    if 'old' in timing:
        fig, ax = plt.subplots(2, 1, figsize=(10, 6))
        for v, c in (('old', 'tab:red'), ('new', 'tab:blue')):
            ax[0].plot(timing[v]['fn'] - timing[v]['fn'][0], 1e3 * timing[v]['res'], '.', ms=2,
                       color=c, label=v)
        ax[0].set(xlabel='Vicon frame', ylabel='stamp jitter [ms]')
        ax[0].legend()
        ax[1].hist(1e3 * timing['offset'], bins=100)
        ax[1].set(xlabel='stamp offset 2.0 - old [ms]', ylabel='frames')
        fig.tight_layout()
        files.append(outdir / 'driver_timing.png')
        fig.savefig(files[-1], dpi=120)
    if '/vicon/odom' in keys:
        o, n, _, _ = keys['/vicon/odom']
        t0 = n[0, 0]
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        for a, c, label in ((o, 'tab:red', 'old'), (n, 'tab:blue', '2.0')):
            ax[0].plot(a[:, 0] - t0, a[:, 3], lw=0.8, color=c, label=label)
            ax[1].plot(a[:, 0] - t0, a[:, 5], lw=0.8, color=c, label=label)
        ax[0].set(ylabel='vx [m/s]')
        ax[1].set(ylabel='wz [rad/s]', xlabel='t [s]')
        ax[0].legend()
        fig.tight_layout()
        files.append(outdir / 'odom_velocity.png')
        fig.savefig(files[-1], dpi=120)
    return files


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('record_bag')
    ap.add_argument('replay_dir', nargs='?', help='replay.sh output (omit for drivers only)')
    ap.add_argument('-o', '--out', default=None, help='report directory (default: replay_dir)')
    ap.add_argument('--body', default='Jackal', help='robot subject name')
    ap.add_argument('--root2map', type=float, nargs=2, default=[2.2078, 1.791],
                    help='init_root2map x y (mocap origin is at minus this in map)')
    args = ap.parse_args()
    out = pathlib.Path(args.out or args.replay_dir or '.')
    out.mkdir(parents=True, exist_ok=True)

    lines = [f'# Mocap pipeline comparison: pre-2.0 vs 2.0', '',
             f'record: `{args.record_bag}`, replay: `{args.replay_dir}`', '']
    frames = load_driver(args.record_bag, args.body)
    timing = driver_report(frames, lines)
    keys = {}
    if args.replay_dir:
        origin = (-args.root2map[0], -args.root2map[1])
        record_span = {v: frames[v][-1]['stamp'] - frames[v][0]['stamp'] for v in ('old', 'new')}
        keys = estimator_report(load_estimators(args.replay_dir), origin, lines, record_span)
    files = plots(timing, keys, out)
    lines += [f'![{f.stem}]({f.name})' for f in files]
    report = '\n'.join(lines) + '\n'
    (out / 'report.md').write_text(report)
    print(report)
    print(f'written: {out / "report.md"}' + ''.join(f', {f}' for f in files))


if __name__ == '__main__':
    main()
