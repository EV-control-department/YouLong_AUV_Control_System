"""Validation runs for the minimal patch: does it stop the ghosts/explosion, and
does the estimator still produce usable positions once a real baseline exists?

Scenarios (all 3 drums + 1 blue drum from the SAUVC finals scene):
  forward          50 steps @10 Hz, 0.30 m/s straight at the drum row -> the
                   stereo baseline (0.1 m) is the ONLY parallax.
  forward+lateral  50 forward steps then 35 lateral steps at 0.30 m/s
                   (3.5 m sweep, like the recorded ACQUIRE manoeuvre).
"""
from __future__ import annotations

import io
import contextlib
import math

import numpy as np

import harness
import synthetic_replay as sr


def quiet_run(module, **kw):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        out = sr.run(module, verbose=False, **kw)
    return out


def summarize(tag, out):
    node = out['node']; hist = out['history']
    red_ids = {iid for (c, cp, iid) in node.ray_history if c == 4}
    pubs = [(h, p) for h in hist for p in h['pub']]
    if pubs:
        dv = np.array([math.dist(p['world'], h['pos']) for h, p in pubs])
        red = [(h, p) for h, p in pubs if p['name'] == 'red_drump']
        blue = [(h, p) for h, p in pubs if p['name'] == 'blue_drump']
        def gt_err(entries, gts):
            if not entries:
                return None
            e = np.array([min(math.dist(p['world'], g) for g in gts) for _, p in entries])
            return float(np.median(e)), float(np.percentile(e, 90)), float(e.max())
        re_ = gt_err(red, sr.WORLD['red_drump'])
        be = gt_err(blue, sr.WORLD['blue_drump'])
        print(f'{tag}\n  red instances={len(red_ids)} max_id={max(red_ids) if red_ids else -1} '
              f'published={len(pubs)}  ghost(d<1m)={100*np.mean(dv<1.0):.1f}%')
        print(f'  red publications n={len(red)}: '
              + (f'GT err median={re_[0]:.2f} p90={re_[1]:.2f} max={re_[2]:.2f} m' if re_ else 'none'))
        print(f'  blue publications n={len(blue)}: '
              + (f'GT err median={be[0]:.2f} p90={be[1]:.2f} max={be[2]:.2f} m' if be else 'none'))
    else:
        print(f'{tag}\n  red instances={len(red_ids)} max_id={max(red_ids) if red_ids else -1} '
              f'published=0 (honest refusal: no bundle reached the parallax gate)')


def main():
    shipped = harness.load_position_module(harness.SHIPPED_SNAPSHOT)
    fixed = harness.load_position_module()          # tracked file, extrinsic fixed
    pm = sr.load_patched()

    print('=== forward only (no lateral motion; the 0.1 m stereo baseline is the only parallax) ===')
    summarize('B) SHIPPED snapshot (180deg front matrix)',
              quiet_run(shipped, optical_render=sr.CORRECT_FRONT))
    summarize('A) extrinsic-fixed estimator, self-consistent pixels',
              quiet_run(fixed, optical_render=None))
    summarize('B-fixed) extrinsic-fixed estimator on documented pixels',
              quiet_run(fixed, optical_render=sr.CORRECT_FRONT))
    summarize('F) extrinsic-fixed estimator, 22 m range (START x=2)',
              quiet_run(fixed, optical_render=sr.CORRECT_FRONT, start=[2.0, 0.0, 0.04]))
    summarize('C) PATCHED estimator, documented pixels',
              quiet_run(pm, optical_render=sr.CORRECT_FRONT))
    print()
    print('=== forward + 3.5 m lateral sweep in 0.1 s (like the recorded ACQUIRE manoeuvre) ===')
    summarize('B2) SHIPPED snapshot + sweep',
              quiet_run(shipped, optical_render=sr.CORRECT_FRONT,
                        n_steps=85, lateral_start=50, lateral_speed=-1.0))
    summarize('B2-fixed) extrinsic-fixed + sweep',
              quiet_run(fixed, optical_render=sr.CORRECT_FRONT,
                        n_steps=85, lateral_start=50, lateral_speed=-1.0))
    summarize('C2) PATCHED estimator + sweep',
              quiet_run(pm, optical_render=sr.CORRECT_FRONT,
                        n_steps=85, lateral_start=50, lateral_speed=-1.0))
    print()
    print('=== control: no extrinsic bug at all (pixels and estimator agree) ===')
    summarize('A2) extrinsic-fixed estimator, self-consistent + sweep',
              quiet_run(fixed, n_steps=85, lateral_start=50, lateral_speed=-1.0))


if __name__ == '__main__':
    main()
