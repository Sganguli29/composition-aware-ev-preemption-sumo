"""Statistics, tables and figures for the paper, from paper/data/runs/*.json.

    python paper/analyze.py      # writes data/*.csv, results/ and figures/
"""
import json
import sys
import zipfile
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from scipy import stats

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from controllers import CLASS_WEIGHTS                      # noqa: E402
from simulate import DEMANDS, RAW, SEEDS, SHARES, jobs, job_id   # noqa: E402

CLASSES = ['two_wheeler', 'car', 'auto', 'bus', 'truck']
CONDS = [(d, s) for d in DEMANDS for s in SHARES]
OUT, FIG, DATA = HERE / 'results', HERE / 'figures', HERE / 'data'
R = {}                                                      # everything reported


def load():
    want = [job_id(j) for j in jobs('all')]
    if not RAW.exists():                                    # fresh clone: unpack the stored runs
        zipfile.ZipFile(DATA / 'runs.zip').extractall(DATA)
    missing = [w for w in want if not (RAW / f'{w}.json').exists()]
    if missing:
        sys.exit(f'{len(missing)} runs missing, e.g. {missing[:3]}; run simulate.py first')
    runs, queues, events = [], [], []
    for w in want:
        r = json.loads((RAW / f'{w}.json').read_text())
        key = {k: r[k] for k in ('id', 'share', 'demand', 'seed', 'p', 'r', 'seepage', 'step')}
        (nm, mm), (nc, mc) = r['delay']['mainline'], r['delay']['cross']
        runs.append(dict(key, **{f'ev_{k}': v for k, v in r['ev'].items()},
                         main_delay=mm, cross_delay=mc, n_main=nm, n_cross=nc,
                         all_delay=(nm * mm + nc * mc) / (nm + nc),
                         unfinished=r['window']['unfinished'], undeparted=r['window']['undeparted'],
                         vehicles=r['vehicles'], collisions=r['collisions'],
                         emergency_braking=r['emergency_braking'], passes=r.get('passes'),
                         tw_approaches=r.get('tw_approaches'), queues_censored=r.get('queues_censored')))
        queues += [dict(key, **q) for q in r.get('queues', [])]
        events += [dict(key, time=e[0], junction=e[1], event=e[2], detail=e[3]) for e in r['events']]
    return pd.DataFrame(runs), pd.DataFrame(queues), pd.DataFrame(events)


def tci(x):
    """Mean, 95% t interval and two-sided p for paired differences."""
    x = np.asarray(x, float)
    m = x.mean()
    if np.allclose(x, x[0]):
        return dict(mean=m, lo=m, hi=m, p=float(m == 0), n=len(x))
    h = stats.t.ppf(.975, len(x) - 1) * stats.sem(x)
    return dict(mean=m, lo=m - h, hi=m + h, p=stats.ttest_1samp(x, 0).pvalue, n=len(x))


def holm(p):
    p = np.asarray(p, float)
    o = np.argsort(p)
    adj = np.minimum(1, np.maximum.accumulate((len(p) - np.arange(len(p))) * p[o]))
    out = np.empty(len(p))
    out[o] = adj
    return out


def paired(main, measure, comps):
    """Per-condition and pooled paired differences a - b, Holm-corrected over the family."""
    wide = main.pivot_table(index=['demand', 'share', 'seed'], columns='c', values=measure)
    rows, pooled = [], []
    for a, b in comps:
        d = wide[a] - wide[b]
        rows += [dict(measure=measure, a=a, b=b, demand=c[0], share=c[1], **tci(d.loc[c])) for c in CONDS]
        pooled.append(dict(measure=measure, a=a, b=b, **tci(d.groupby('seed').mean())))
    t = pd.DataFrame(rows)
    t['p_holm'] = holm(t.p)
    return t, pd.DataFrame(pooled)


def clearance(q):
    q['obs'] = q.clear_s + 2                                # controllers start at the all-red
    q['b'] = q.two_wheeler / q.n
    ell = q.offset_tw / q.two_wheeler.clip(lower=1)
    q['P2'] = 3 + 2 * q.n / 3
    work = sum(CLASS_WEIGHTS[c] * q[c] for c in CLASSES) / 3
    q['P3'] = 3 + work * (1 + .65 * q.b ** 2 + .35 * ell * q.b)
    base = q[q.seepage & (q.step == .2)].copy()
    R['queues_total'] = len(base)
    R['queues_not_cleared_in_green'] = int((base.clear_s > 35).sum())
    R['ell_mean_per_queue'] = float((base.offset_tw / base.two_wheeler.clip(lower=1)).mean())
    R['P2_by_condition'] = [dict(demand=d, share=s, n=len(g), bias=(g.P2 - g.obs).mean(),
                                 under_pct=100 * (g.P2 < g.obs).mean(), obs=g.obs.mean(),
                                 P3_bias=(g.P3 - g.obs).mean())
                            for (d, s), g in base.groupby(['demand', 'share'])]
    train, test = base[base.seed <= 10], base[base.seed > 10].copy()
    models = {'Fitted: count': lambda x: [x.n],
              'Fitted: count and count × share': lambda x: [x.n, x.n * x.b],
              'Fitted: count per class': lambda x: [x[c] for c in CLASSES],
              'Fitted: queue extent': lambda x: [x.extent],
              'Fitted: queue extent and count': lambda x: [x.extent, x.n]}
    coef = {}
    for name, f in models.items():
        X = lambda x: np.column_stack([np.ones(len(x)), *f(x)])
        beta = np.linalg.lstsq(X(train), train.obs, rcond=None)[0]
        coef[name], test[name] = beta.tolist(), X(test) @ beta
    R['coefficients'], R['heldout_n'] = coef, len(test)
    rows = []
    for name in ['P2', 'P3', *models]:
        e = test[name] - test.obs
        rows.append(dict(predictor=name, MAE=e.abs().mean(),
                         R2=1 - (e ** 2).sum() / ((test.obs - test.obs.mean()) ** 2).sum(),
                         **{f'bias_{int(s * 100)}': e[test.share == s].mean() for s in SHARES}))
    t1 = pd.DataFrame(rows)
    # Seed-level bootstrap of MAE differences.
    rng = np.random.default_rng(0)
    seeds = np.array(sorted(test.seed.unique()))
    draws = rng.choice(seeds, (10000, len(seeds)))
    size = test.groupby('seed').size()
    def boot(a, b):
        diff = ((test[a] - test.obs).abs() - (test[b] - test.obs).abs())
        tot = diff.groupby(test.seed).sum()
        d = tot.loc[draws.ravel()].to_numpy().reshape(draws.shape).sum(1) \
            / size.loc[draws.ravel()].to_numpy().reshape(draws.shape).sum(1)
        return dict(mean=diff.mean(), lo=np.quantile(d, .025), hi=np.quantile(d, .975))
    R['MAE_P3_minus_P2'] = boot('P3', 'P2')
    R['MAE_class_minus_extent'] = boot('Fitted: count per class', 'Fitted: queue extent')
    # Contribution of seepage at the higher demand.
    hi = q[(q.demand == 1800) & (q.step == .2)]
    m = hi.groupby(['seepage', 'share', 'seed']).obs.mean()
    R['seepage_clearance'] = {str(s): tci(m[False, s] - m[True, s]) for s in SHARES}
    R['composition_total_10_to_70'] = tci(m[True, .1] - m[True, .7])
    R['clearance_mean_1800'] = {f'{"on" if k else "off"}_{s}': m[k, s].mean() for k in (True, False) for s in SHARES}
    # Time-step check.
    fine = q[q.step == .1]
    chk = []
    for (s, k), g in fine.groupby(['share', 'seed']):
        c = base[(base.share == s) & (base.seed == k) & (base.demand == 1800)]
        chk.append(dict(share=s, seed=k, bias_01=(g.P2 - g.obs).mean(), bias_02=(c.P2 - c.obs).mean()))
    R['timestep'] = chk
    return base, t1, test


def controllers_study(runs, ev):
    main = runs[runs.seepage & (runs.step == .2)].copy()
    main['c'] = main.p + '+' + main.r
    R['ev_unfinished'] = int((~runs[runs.step == .2].ev_finished).sum())
    R['ev_depart_delay_max'] = float(runs.ev_depart_delay.max())
    R['window_unfinished'] = int(main.unfinished.sum())
    R['window_undeparted'] = int(main.undeparted.sum())
    P = [('P1+R0', 'P0+R0'), ('P2+R0', 'P0+R0'), ('P3+R0', 'P0+R0'), ('P2+R0', 'P1+R0'), ('P3+R0', 'P2+R0')]
    REC = [(f'P3+R{i}', 'P3+R0') for i in (1, 2, 3)] + [('P3+R3', 'P3+R2')]
    parts = [paired(main, 'ev_time_loss', P)] + [paired(main, m, REC) for m in ('cross_delay', 'main_delay', 'all_delay')]
    # Separate families: travel time and background delay of each preemption policy against fixed time.
    VS0 = P[:3]
    parts.append(paired(main, 'ev_duration', VS0))
    for m in ('cross_delay', 'main_delay', 'all_delay'):
        main[m + '_vs_fixed'] = main[m]
        parts.append(paired(main, m + '_vs_fixed', VS0))
    cond, pooled = (pd.concat(x, ignore_index=True) for x in zip(*parts))
    own = cond[(cond.a == 'P3+R0') & (cond.b == 'P2+R0')].copy()
    own['p_holm_own_family'] = holm(own.p)
    R['P3_vs_P2'] = own.to_dict('records')
    R['travel_time_mean_s'] = {str(k): v for k, v in main.groupby(['c', 'demand', 'share']).ev_duration.mean().items()}
    q = main[main.r == 'R0'].groupby(['p', 'demand', 'share']).ev_time_loss
    R['ev_time_loss_quartiles'] = {str(k): v.tolist() for k, v in q.apply(lambda x: np.percentile(x, [0, 25, 50, 75, 100])).items()}
    t2 = main.pivot_table(index=['demand', 'share'], columns='c', values='ev_time_loss')
    R['ev_stops_mean'] = main.groupby('c').ev_stops.mean().to_dict()
    # Triggers of P2 and P3, paired by junction; negative means P3 starts earlier.
    pre = ev[(ev.event == 'preempt_begin') & ev.seepage & (ev.r == 'R0')]
    tp = pre.pivot_table(index=['demand', 'share', 'seed', 'junction'], columns='p', values='time')
    tp['close'] = ((tp.P3 - tp.P2).abs() <= 1 + 1e-9).where(tp.P2.notna() & tp.P3.notna())
    R['triggers_within_1s_pct'] = {str(k): 100 * v for k, v in tp.groupby(['demand', 'share']).close.mean().items()}
    R['trigger_P3_minus_P2_s'] = {str(k): v for k, v in (tp.P3 - tp.P2).groupby(['demand', 'share']).mean().items()}
    n0 = pre[pre.p.isin(['P2', 'P3'])].assign(empty=lambda x: x.detail.str.startswith('n=0;'))
    R['empty_queue_pct'] = {str(k): 100 * v for k, v in n0.groupby(['p', 'demand', 'share']).empty.mean().items()}
    rec = ev[(ev.event == 'recovery_begin') & ev.r.isin(['R2', 'R3'])].assign(s=lambda x: x.detail.astype(float))
    g = rec.groupby(['r', 'demand', 'share']).s
    R['recovery_at_lower_bound_pct'] = {str(k): 100 * v for k, v in g.apply(lambda x: (x <= 5.005).mean()).items()}
    R['recovery_mean_s'] = {str(k): v for k, v in g.mean().items()}
    # Safety counters.
    for col in ('emergency_braking', 'collisions'):
        w = main.pivot_table(index=['demand', 'share', 'seed'], columns='c', values=col)
        R[f'{col}_P2_minus_P0'] = tci((w['P2+R0'] - w['P0+R0']).groupby('seed').mean())
        cells = main.groupby(['demand', 'share', 'c'])[col].mean()
        R[f'{col}_cell_range'] = [cells.min(), cells.max()]
    # Seepage effect on the ambulance and on passes.
    a = runs[(runs.demand == 1800) & (runs.step == .2) & (runs.r == 'R0')]
    w = a[a.p == 'P2'].pivot_table(index=['share', 'seed'], columns='seepage', values='ev_time_loss')
    R['seepage_ev_P2'] = {str(s): tci((w[False] - w[True]).loc[s]) for s in SHARES}
    w0 = a[a.p == 'P0'].pivot_table(index=['share', 'seed'], columns='seepage', values='ev_time_loss')
    R['seepage_ev_P0'] = {str(s): tci((w0[False] - w0[True]).loc[s]) for s in SHARES}
    g = a[a.p == 'P0'].groupby(['share', 'seepage'])[['passes', 'tw_approaches']].sum()
    R['passes_per_tw_approach'] = {str(k): v for k, v in (g.passes / g.tw_approaches).items()}
    return main, cond, pooled, t2


def figures(base, test, main, cond):
    plt.rcParams.update({'font.family': 'serif', 'font.size': 8, 'axes.spines.top': False,
                         'axes.spines.right': False, 'savefig.dpi': 300, 'legend.frameon': False})
    blue, orange, green = '#0072B2', '#D55E00', '#009E73'
    fig, ax = plt.subplots(1, 3, figsize=(7.1, 2.2), sharey=True, layout='constrained')
    for k, (a, s) in enumerate(zip(ax, SHARES)):
        g = base[base.share == s].assign(bin=lambda x: (x.n - 1) // 4)
        g = g.groupby('bin').filter(lambda x: len(x) >= 10).groupby('bin')
        x = g.size().index * 4 + 2.5
        a.fill_between(x, g.obs.quantile(.1), g.obs.quantile(.9), color='#ddd', lw=0, label='Observed 10–90%')
        a.plot(x, g.obs.mean(), 'D-', c='k', ms=3.5, lw=1.2, label='Observed mean')
        a.plot(x, g.P2.mean(), 'o-', c=blue, ms=3.5, lw=1.2, label='P2 (count)')
        a.plot(x, g.P3.mean(), 's--', c=orange, ms=3.5, lw=1.2, label='P3 (composition)')
        a.set(title=f'Two-wheeler share {s:.0%}', xlabel='Queued vehicles at green onset')
        a.title.set_fontsize(8)
    ax[0].set_ylabel('Clearance time (s)')
    ax[0].legend(fontsize=6.5, loc='upper left')
    fig.savefig(FIG / 'figure1_clearance.png'); plt.close(fig)

    # Predicted against actual clearance, held-out seeds.
    shades = dict(zip(SHARES, ('#6baed6', '#2171b5', '#08306b')))
    fig, ax = plt.subplots(1, 3, figsize=(7.1, 2.75), sharex=True, sharey=True, layout='constrained')
    mix = test.sample(frac=1, random_state=0)                # so that no share hides another
    for a, (col, title) in zip(ax, (('P2', 'P2 (count)'), ('P3', 'P3 (composition)'),
                                    ('Fitted: queue extent', 'Fitted: queue extent'))):
        a.plot([0, 32], [0, 32], c='k', lw=.8, zorder=3)
        a.scatter(mix.obs, mix[col], s=5, lw=0, alpha=.55, c=mix.share.map(shades))
        a.set(xlabel='Actual clearance time (s)', xlim=(0, 32), ylim=(0, 32), box_aspect=1,
              xticks=range(0, 40, 10), yticks=range(0, 40, 10))
        a.set_title(f'{title}, MAE {(test[col] - test.obs).abs().mean():.2f} s', fontsize=8)
    ax[0].set_ylabel('Predicted clearance time (s)')
    fig.legend(handles=[plt.Line2D([], [], marker='o', ls='', ms=4, c=c, label=f'{s:.0%} two-wheelers')
                        for s, c in shades.items()], loc='outside lower center', ncol=3, fontsize=7)
    fig.savefig(FIG / 'figure2_predicted_vs_actual.png', bbox_inches='tight', pad_inches=.04); plt.close(fig)

    # Ambulance time loss in every seed.
    pol = [('P0', '#555555', 'Fixed time (P0)'), ('P1', green, 'Distance (P1)'),
           ('P2', blue, 'Count (P2)'), ('P3', orange, 'Composition (P3)')]
    rng = np.random.default_rng(0)
    fig, ax = plt.subplots(1, 2, figsize=(7.1, 2.7), sharey=True, layout='constrained')
    for a, d in zip(ax, DEMANDS):
        for i, (p, col, lab) in enumerate(pol):
            for k, s in enumerate(SHARES):
                y = main[(main.c == p + '+R0') & (main.demand == d) & (main.share == s)].ev_time_loss
                x = k + (i - 1.5) * .2
                a.boxplot(y, positions=[x], widths=.15, showfliers=False, patch_artist=True, manage_ticks=False,
                          boxprops=dict(facecolor=col, alpha=.25, edgecolor=col, lw=.8),
                          medianprops=dict(color=col, lw=1.5), whiskerprops=dict(color=col, lw=.8),
                          capprops=dict(color=col, lw=.8))
                a.scatter(x + rng.uniform(-.045, .045, len(y)), y, s=4, c=col, lw=0, alpha=.7, zorder=3)
                a.plot(x, y.mean(), 'D', ms=3.2, mfc='w', mec='k', mew=.7, zorder=4)
        a.set_xticks(range(3), [f'{s:.0%}' for s in SHARES])
        a.set(xlabel='Two-wheeler share')
        a.set_title(f'{d} veh/h per direction', fontsize=8)
        a.grid(axis='y', c='#e8e8e8', lw=.5); a.set_axisbelow(True)
    ax[0].set_ylim(0, 165)
    ax[0].set_ylabel('Ambulance time loss (s)')
    fig.legend(handles=[plt.Rectangle((0, 0), 1, 1, fc=c, ec=c, alpha=.6, label=l) for _, c, l in pol]
               + [plt.Line2D([], [], marker='D', ls='', ms=3.2, mfc='w', mec='k', mew=.7, label='Mean')],
               loc='outside lower center', ncol=5, fontsize=7)
    fig.savefig(FIG / 'figure4_distribution.png'); plt.close(fig)

    # Every controller in every condition.
    order = ['P0+R0', 'P1+R0', 'P2+R0', 'P3+R0', 'P3+R1', 'P3+R2', 'P3+R3']
    fig, ax = plt.subplots(1, 2, figsize=(7.1, 2.75), sharey=True, layout='constrained')
    for a, (col, title, fmt) in zip(ax, (('ev_time_loss', 'Ambulance time loss (s)', '.0f'),
                                         ('all_delay', 'Mean background delay (s/veh)', '.1f'))):
        z = main.pivot_table(index='c', columns=['demand', 'share'], values=col).loc[order]
        im = a.imshow(z, cmap='Blues', aspect='auto')
        mid = z.values.min() + .6 * np.ptp(z.values)
        for (i, j), v in np.ndenumerate(z.values):
            a.text(j, i, f'{v:{fmt}}', ha='center', va='center', fontsize=7, color='w' if v > mid else 'k')
        a.set_xticks(range(6), [f'{s:.0%}' for _, s in z.columns]); a.set_yticks(range(7), order)
        a.set_xticks(np.arange(.5, 6), minor=True); a.set_yticks(np.arange(.5, 7), minor=True)
        a.grid(which='minor', c='w', lw=1.2); a.tick_params(which='both', length=0)
        a.axvline(2.5, c='w', lw=5); a.spines[:].set_visible(False)
        a.set_title(title, fontsize=8, pad=16)
        for x, dem in zip((1, 4), DEMANDS):
            a.text(x, -.62, f'{dem} veh/h', ha='center', va='bottom', fontsize=7)
        a.set_xlabel('Two-wheeler share')
        fig.colorbar(im, ax=a, fraction=.05, pad=.02).outline.set_visible(False)
    fig.savefig(FIG / 'figure5_heatmap.png'); plt.close(fig)

    def dots(path, h, series, ylabel, value, zero, loc):
        fig, ax = plt.subplots(1, 2, figsize=(7.1, h), sharey=True, layout='constrained')
        for a, d in zip(ax, DEMANDS):
            for i, (lab, col, mk) in enumerate(series):
                v = [value(lab, d, s) for s in SHARES]
                m, lo, hi = (np.array([c[k] for c in v]) for k in ('mean', 'lo', 'hi'))
                a.errorbar(np.arange(3) + (i - (len(series) - 1) / 2) * .13, m, [m - lo, hi - m], fmt=mk,
                           c=col, ms=4, lw=1, capsize=2, label=lab)
            a.set_xticks(range(3), [f'{s:.0%}' for s in SHARES])
            a.set(title=f'{d} veh/h per direction', xlabel='Two-wheeler share')
            a.title.set_fontsize(8)
            if zero:
                a.axhline(0, c='k', lw=.6)
            else:
                a.grid(axis='y', c='#e8e8e8', lw=.5); a.set_axisbelow(True)
        lo, hi = ax[0].get_ylim()
        ax[0].set_ylim(lo if zero else 0, hi + .22 * (hi - lo))      # room for the legend
        ax[0].set_ylabel(ylabel)
        ax[1].legend(ncol=4, loc=loc, fontsize=7)
        fig.savefig(path); plt.close(fig)

    sav = cond[cond.measure == 'ev_duration'].set_index(['a', 'demand', 'share'])
    sav = sav.assign(mean=-sav['mean'], lo=-sav.hi, hi=-sav.lo)
    dots(FIG / 'figure3_travel_time.png', 2.2,
         [('P1', green, 's'), ('P2', blue, '^'), ('P3', orange, 'D')], 'Travel time saved vs.\nfixed time (s)',
         lambda p, d, s: sav.loc[(p + '+R0', d, s)], False, 'upper right')
    look = cond[(cond.measure == 'all_delay') & (cond.b == 'P3+R0')].set_index(['a', 'demand', 'share'])
    dots(FIG / 'figure6_recovery.png', 2.0, [('R1', blue, 'o'), ('R2', orange, 's'), ('R3', green, '^')],
         'Added background delay\nvs. R0 (s/veh)', lambda r, d, s: look.loc[('P3+' + r, d, s)], True, 'upper right')


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True); FIG.mkdir(exist_ok=True)
    runs, queues, events = load()
    R['runs'] = int((runs.step == .2).sum())
    base, t1, test = clearance(queues)
    main, cond, pooled, t2 = controllers_study(runs, events)
    figures(base, test, main, cond)
    runs.to_csv(DATA / 'runs.csv', index=False)
    queues.drop(columns=['id']).round(3).to_csv(DATA / 'queues.csv', index=False)
    events.drop(columns=['id']).to_csv(DATA / 'events.csv', index=False)
    t1.to_csv(OUT / 'table1_clearance.csv', index=False)
    t2.to_csv(OUT / 'table2_ambulance.csv')
    cond.to_csv(OUT / 'comparisons_by_condition.csv', index=False)
    pooled.to_csv(OUT / 'comparisons_pooled.csv', index=False)
    (OUT / 'summary.json').write_text(json.dumps(R, indent=1, default=float))
    print(t1.round(2).to_string(), '\n\n', t2.round(1).to_string(), '\n\n', pooled.round(3).to_string())
