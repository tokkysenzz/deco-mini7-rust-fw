"""Analysis for mini7 XY-only CSVs. No connection to the tablet or to the network."""
from collections import Counter
import math
import numpy as np

from analyze import gap_residuals, split_pairs, windows

GUIDE = (
    (0, 15, "Держи перо неподвижно на привычной высоте"),
    (15, 35, "Медленно рисуй маленькие круги"),
    (35, 55, "Делай мелкие поправки с короткими остановками"),
    (55, 75, "Быстро переводи перо между целями"),
    (75, 90, "Несколько раз выведи перо из зоны и верни"),
)


def pct(values, levels=(50, 90)):
    return [round(float(x), 4) for x in np.percentile(values, levels)] if len(values) else []


def vec(x):
    return np.linalg.norm(x, axis=-1)


def window_stats(xy):
    """Use population std in tablet counts. Preserve small but nonzero movement."""
    return dict(n=len(xy), radial=pct(vec(xy.std(1))),
                pp_x=pct(np.ptp(xy[:, :, 0], axis=1)), pp_y=pct(np.ptp(xy[:, :, 1], axis=1)),
                constant=int((np.ptp(xy, axis=1) == 0).all(1).sum()),
                changes=round(float(100*(np.diff(xy, axis=1) != 0).any(2).mean()), 3))


def timings(m, valid):
    dt = np.diff(m[:, 1])[valid]
    if not len(dt):
        return {}
    elapsed = float(dt.sum())
    if not np.isfinite(dt).all() or np.any(dt < 0) or elapsed <= 0:
        raise ValueError('Некорректное время в CSV')
    gaps = []
    for seq, ts, width, shift in gap_residuals(m):
        state = 'unknown' if shift is None else 'recovered' if abs(shift) <= 300 else 'shift'
        gaps.append(dict(seq=seq, t=ts, width=width, residual=shift, state=state))
    return dict(n=len(dt), active_s=round(elapsed/1e6, 6), hz=round(len(dt)*1e6/elapsed, 5),
                us=pct(dt, (50, 95, 99, 99.9, 100)), early=int((dt < 600).sum()),
                nominal=int(((dt >= 600) & (dt <= 1350)).sum()),
                late=int((dt > 1350).sum()), over15=int((dt > 15000).sum()), gaps=gaps)


def motion_stats(m, valid):
    xy = m[:, 2:4]
    delta = np.diff(xy, axis=0)
    length = vec(delta)
    use = np.flatnonzero(valid)
    if not len(use):
        return {}
    j = int(use[np.argmax(length[use])])
    # Surrounding steps within 5 PEN intervals on either side, same direction
    # to within 60 degrees. Do not mix samples from different proximity events.
    neighbors = np.arange(max(0, j-5), min(len(valid), j+6))
    k = neighbors[(neighbors != j) & valid[neighbors] & (m[neighbors, 6] == m[j, 6])
                  & (length[neighbors] > 0)]
    support = int((delta[k] @ delta[j] >= .5 * length[k] * length[j]).sum()) if length[j] else 0
    fast = valid & (np.diff(m[:, 0]) == 1) & (np.diff(m[:, 1]) >= 600) & (np.diff(m[:, 1]) <= 1350)
    # Symmetric one-packet returns are candidates for inspection, not proof of noise.
    smaller = np.minimum(length[:-1], length[1:])
    turns = np.flatnonzero(fast[:-1] & fast[1:] & (smaller >= 20)
                           & (vec(xy[2:]-xy[:-2]) <= .25*smaller)) + 1
    holds = windows((length == 0) & valid & (np.diff(m[:, 0]) == 1))
    longest = {}
    if len(holds):
        lo, hi = holds[np.argmax(holds[:, 1] - holds[:, 0])]
        longest = dict(samples=int(hi-lo+1), ms=round(float(m[hi, 1]-m[lo, 1])/1000, 3),
                       t=round(float(m[lo, 1])/1e6, 4))
    return dict(step=pct(length[use], (50, 95, 99, 99.9, 100)),
                peak_seq=int(m[j+1, 0]), peak_t=round(float(m[j+1, 1])/1e6, 4),
                peak_dt=round(float(m[j+1, 1]-m[j, 1]), 1), support=support, neighbors=len(k),
                reversals=len(turns), reversal_seq=m[turns[:12], 0].astype(int).tolist(),
                longest=longest)


def valid_windows(m):
    """Indices of windows of 200 PEN samples. No overlap, events or long stalls."""
    n = len(m)//200
    if not n:
        return np.empty((0, 200), dtype=np.int64)
    idx = np.arange(n*200).reshape(n, 200)
    l, h = idx[:, 0], idx[:, -1]
    elapsed = m[h, 1]-m[l, 1]
    good = ((m[l, 6] == m[h, 6]) & (m[h, 0]-m[l, 0] == 199)
            & (elapsed >= 190000) & (elapsed <= 210000)
            & (np.diff(m[idx, 1], axis=1).max(1) <= 2350))
    return idx[good]


def recover_paired(m, version):
    """Return conditional estimates. A 2-bit counter aliases multiples of four."""
    if version not in (35, 36, 37):
        raise ValueError('Для парных записей укажи версию 35, 36 или 37')
    a, b = m[:, 4:6].astype(np.int32).T
    if np.any((a < 0) | (a > 127) | (b < 0) | (b > 127)):
        raise ValueError('Некорректные поля парной диагностики')
    slots = (a >> 6) + 2*(b >> 6)
    same_range = np.diff(m[:, 6]) == 0
    ds = np.diff(slots) % 4
    good = same_range & (ds == 1) & (np.diff(m[:, 0]) == 1)
    if same_range.sum() < 3 or good.sum() < .8*same_range.sum():
        raise ValueError('Счётчик парных данных не подтверждён. Проверь режим записи.')
    raw, exact, _ = split_pairs(m, version)
    # Discard any transition where the preceding sample is uncertain.
    exact[0] = False
    exact[1:] &= good & (np.diff(m[:, 1]) < 2350)
    clipped = int(np.isin(m[:, 4:6].astype(int) & 63, [0, 63]).any(1).sum())
    repeats = int(((ds == 0) & same_range & (np.diff(m[:, 2:6], axis=0) == 0).all(1)).sum())
    summary = dict(usable=int(exact.sum()), clipped=clipped, repeats=repeats,
                   advances={str(k): int((ds[same_range] == k).sum()) for k in range(4)})
    return raw, exact, summary


def held_motion(m, raw, exact):
    """Describe input drift while reported XY stays fixed, without inferring intent.

    Compare non-overlapping 20-sample means to the first block of each
    constant run. Require two later means to point within 45 degrees of
    one another. Keep the smaller of those two displacements.
    """
    fixed = (np.diff(m[:,2:4],axis=0)==0).all(1)
    clean = exact[1:] & exact[:-1] & (np.diff(m[:,6])==0)
    clean &= (np.diff(m[:,0])==1) & (np.diff(m[:,1])<2350)
    rows = []
    for lo,stop in windows(clean & fixed):
        hi = stop+1
        count = (hi-lo)//20
        if count < 3:
            continue
        blocks = raw[lo:lo+20*count].reshape(-1,20,2).mean(1)
        delta = blocks[1:]-blocks[0]
        mag = vec(delta)
        agree = (delta[1:]*delta[:-1]).sum(1) >= (2**-.5)*mag[1:]*mag[:-1]
        score = np.where(agree,np.minimum(mag[1:],mag[:-1]),0.)
        k = int(score.argmax())
        rows.append(dict(start=round(float(m[lo,1]/1e6),4),seq=int(m[lo,0]),
                         samples=int(hi-lo),duration_ms=round(float(m[hi-1,1]-m[lo,1])/1000,3),
                         drift=round(float(score[k]),4)))
    rows.sort(key=lambda z:-z['drift'])
    return dict(runs=len(rows),top=rows[:5])


def paired_motion(m, raw, exact, offset_s, guided):
    """Centered 25-sample local line, a motion reference rather than a latency sensor."""
    runs = windows(exact)
    estimates = []
    for lo, hi in runs:
        if hi-lo < 25:
            continue
        x = np.lib.stride_tricks.sliding_window_view(raw[lo:hi].astype(float), 25, axis=0)
        t = np.arange(-12, 13)
        v = (x @ t) / (t @ t)
        speed = vec(v)
        center = m[lo+12:hi-12]
        err = x.mean(axis=-1)-center[:, 2:4]
        lag = (err*v).sum(1) / np.maximum(.001, speed**2)
        transverse = np.abs(err[:, 0]*v[:, 1]-err[:, 1]*v[:, 0])/np.maximum(.001, speed)
        estimates.append(np.column_stack((center[:, 1]/1e6+offset_s, speed, lag, transverse)))
    if not estimates:
        return []
    a = np.vstack(estimates)
    rows = []
    for low, high in ((1, 3), (3, 6), (6, 12), (12, 25)):
        use = (a[:, 1] >= low) & (a[:, 1] < high)
        if guided:
            use &= (a[:, 0] >= 16) & (a[:, 0] < 74)
        if use.sum() >= 25:
            rows.append(dict(low=low, high=high, n=int(use.sum()), lag=pct(a[use, 2]),
                             transverse=pct(a[use, 3])))
    return rows


def analyze(m, leaves, counts, mode='normal', version=None, guided=False, offset_s=0.):
    if not math.isfinite(offset_s) or offset_s < 0:
        raise ValueError('Некорректное смещение начала записи')
    result = dict(counts=dict(counts), mode=mode, version=version, guided=guided, warnings=[])
    if not len(m):
        result['warnings'].append('Нет данных пера.')
        return result
    if not np.isfinite(m).all() or (np.diff(m[:, 1]) < 0).any() or (np.diff(m[:, 0]) <= 0).any():
        raise ValueError('Нарушена последовательность или время пакетов')
    if not ((m[:, 2:4] >= 0) & (m[:, 2:4] <= [35560, 22219])).all():
        raise ValueError('Координаты вне диапазона Deco mini7')
    valid = np.diff(m[:, 6]) == 0
    result.update(timing=timings(m, valid), motion=motion_stats(m, valid))
    if counts.get('KEYS', 0) or counts.get('OTHER', 0):
        result['warnings'].append('Между PEN встречаются другие отчёты. Они могут занять слот USB.')
    if mode == 'normal' and np.any(m[:, 4:6]):
        result['warnings'].append('Поля tilt ненулевые. Диагностика не декодирована без явного выбора режима.')
    exits = []
    for j, ts, g in leaves:
        if j < 0 or m[j, 6] != g:
            continue
        k = j
        while k > 0 and m[k-1, 6] == g and np.array_equal(m[k-1, 2:6], m[j, 2:6]):
            k -= 1
        exits.append(dict(t=round(ts/1e6, 4), equal=j-k, elapsed_us=round(float(ts-m[k, 1]), 1)))
    result['exits'] = exits
    result['exit_counts'] = dict(Counter(str(x['equal']) for x in exits))
    idx = valid_windows(m)
    result['windows'] = len(idx)
    xy = m[:, 2:4]
    source = xy
    if mode == 'paired':
        try:
            raw, exact, result['pairs'] = recover_paired(m, version)
        except ValueError as exc:
            result['warnings'].append(str(exc))
        else:
            result['moving'] = paired_motion(m, raw, exact, offset_s, guided)
            result['fixed_output'] = held_motion(m,raw,exact)
            idx = idx[exact[idx].all(1)]
            source = raw
    result['usable_windows'] = len(idx)
    if len(idx):
        lowpass = source[idx].reshape(-1, 10, 20, 2).mean(2)
        include = vec(np.ptp(lowpass, axis=1)) <= 15
        result['quiet_source'] = 'raw' if 'pairs' in result else 'out'
        if include.any():
            result['quiet'] = window_stats(xy[idx[include]])
            if 'pairs' in result:
                result['quiet_raw'] = window_stats(source[idx[include]])
        if guided:
            at = m[:, 1]/1e6+offset_s
            guide_mask = (at[idx[:, 0]] >= 1) & (at[idx[:, -1]] < 14)
            if guide_mask.any():
                result['hold'] = window_stats(xy[idx[guide_mask]])
                if 'pairs' in result:
                    result['hold_raw'] = window_stats(source[idx[guide_mask]])
    if guided:
        result['phases'] = [dict(begin=start, end=end, cue=cue,
                                 pen=int(((m[:, 1]/1e6+offset_s >= start)
                                          & (m[:, 1]/1e6+offset_s < end)).sum()),
                                 leaves=sum(start <= t/1e6+offset_s < end for _, t, _ in leaves))
                            for start, end, cue in GUIDE]
    if not result['timing']:
        result['warnings'].append('Недостаточно соседних пакетов PEN в одной зоне.')
    return result
