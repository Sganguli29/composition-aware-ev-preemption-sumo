# Experiments behind the paper

Code, per-run data and analysis for *Does Two-Wheeler Seepage Break Queue-Clearance Preemption?*

The original experiment directory was lost. This one was rebuilt from the paper's Method section, using the controllers in the repository root (`controllers.py`) unchanged. All runs were repeated, so the numbers differ slightly from earlier drafts.

## Reproduce
```bash
pip install -r paper/requirements.txt
python paper/analyze.py      # tables, statistics and figures, from the stored runs
python paper/simulate.py     # optional: repeats missing runs (964 take about an hour on 4 cores)
```

## Contents
| Path | What it holds |
|---|---|
| `data/runs.zip` | the raw output of every run, read by `analyze.py` |
| `data/runs.csv` | one row per run: ambulance, background delay, safety counters |
| `data/queues.csv` | every queue discharge observed in the fixed-time runs |
| `data/events.csv` | every controller event (preemption, recovery) |
| `results/` | Tables 1 and 2, all paired comparisons, and `summary.json` with the other figures quoted in the text |
| `figures/` | Figures 1 to 6 |

To repeat the simulations from scratch, empty `data/runs/` first and then run `simulate.py`.

Runs: 840 controller runs, 120 without seepage, and 4 with a 0.1 s time step.

## Choices the paper does not fully specify
- Queue discharge is observed on the eastbound approaches only. The ambulance is not counted, and the green already showing at t = 0 is ignored.
- Passes are counted on both mainline directions, sampled once per second.
- "Count × share" uses the two-wheeler share of the queue, not of the demand.
- Holm's correction runs over all comparisons and conditions within one measure: 30 for ambulance time loss, 24 for each background delay measure.
- Comparisons of travel time and background delay against fixed-time control form their own families of 18 each (`ev_duration` and the measures ending in `_vs_fixed`).
- The mean error of P3 minus P2 is bootstrapped over the ten held-out seeds.

The vehicle parameters are assumptions and are not calibrated to field data.
