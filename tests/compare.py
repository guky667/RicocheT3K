"""Compares the ref and new runs that tests/run.sh made. Exit code 1 if any case differs."""
import sys
import numpy as np

if sys.argv[1] == '--channels':
    # Stereo runs (run.sh --stereo): in Active mode with a fixed Mix, Mix 0 = right silent, Mix 100 = left silent.
    work, cases, targets = sys.argv[2], sys.argv[3], sys.argv[4:]
    rows = [l.split() for l in open(cases) if l.strip() and not l.startswith('#')]
    bad = checked = 0
    for t in targets:
        for bs in (64, 128, 256):
            for i, c in enumerate(rows, 1):
                mix, glide, pattern = float(c[2]), c[8] == '1', int(c[11])
                if glide or pattern in (4, 5, 6) or mix not in (0.0, 100.0):
                    continue
                lr = np.fromfile(f'{work}/{t}-{bs}-{i}-new.raw.lr', np.float32).reshape(-1, 2)
                quiet = lr[:, 1] if mix == 0 else lr[:, 0]
                checked += 1
                if np.abs(quiet).max() > 1e-6:
                    bad += 1
                    print(f'  LEAK {t} {bs} frames, case {i}: {"right" if mix == 0 else "left"} output not silent ({np.abs(quiet).max():.2e})')
    print(f'channels: {checked - bad}/{checked} silent where they should be')
    sys.exit(1 if bad else 0)

work, cases, targets = sys.argv[1], sys.argv[2], sys.argv[3:]
n = sum(1 for l in open(cases) if l.strip() and not l.startswith('#'))
bad = 0
for t in targets:
    for bs in (64, 128, 256):
        same = splices = 0
        worst = -999.0
        for i in range(1, n + 1):
            p = f'{work}/{t}-{bs}-{i}'
            la, lb = open(p + '-ref.log').read(), open(p + '-new.log').read()
            a = np.fromfile(p + '-ref.raw', np.float32).astype(np.float64)
            b = np.fromfile(p + '-new.raw', np.float32)
            d, pk = np.abs(a - b).max(), max(np.abs(a).max(), 1e-12)
            if d > 0:
                worst = max(worst, 20 * np.log10(d / pk))
            splices += la.count('\n')
            if la == lb and d / pk < 1e-5:  # same splices and residue below -100 dB
                same += 1
            else:
                bad += 1
                print(f'  DIFF {t} {bs} frames, case {i}: splices {"same" if la == lb else "differ"}, residue {20*np.log10(d/pk):.0f} dB')
        print(f'{t:3} {bs:3} frames: {same}/{n} cases identical, {splices} splices, worst residue {"none (bit-exact)" if worst == -999 else f"{worst:.0f} dB"}')
print('PASS' if bad == 0 else f'FAIL: {bad} case runs differ')
sys.exit(1 if bad else 0)
