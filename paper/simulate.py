"""Run the paper's SUMO experiments on top of the repository's controllers.

    python paper/simulate.py                 # all 960 runs + time-step check
    python paper/simulate.py --study smoke   # a few quick runs

The network, demand generator and controllers are imported unchanged from the
repository root. Completed runs are cached, so an interrupted batch resumes.
"""
import argparse
import json
import multiprocessing as mp
import os
import random
import sys
import tempfile
import time
import traceback
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

SHARES = (0.1, 0.4, 0.7)
DEMANDS = (1050, 1800)            # mainline veh/h per direction
SEEDS = tuple(range(1, 21))
CONTROLLERS = (('P0', 'R0'), ('P1', 'R0'), ('P2', 'R0'),
               ('P3', 'R0'), ('P3', 'R1'), ('P3', 'R2'), ('P3', 'R3'))
DEMAND_END, SIM_END = 660, 900    # seconds
EV_WINDOW = (360.0, 436.0)        # one 76 s signal cycle
RAW = HERE / 'data' / 'runs'
LATERAL = ('width', 'minGapLat', 'maxSpeedLat', 'lcSublane', 'lcPushy')


def ev_departure(seed):
    return round(random.Random(f'ev-departure-{seed}').uniform(*EV_WINDOW), 2)


def jobs(study):
    """Each job: share, demand, seed, preemption, recovery, seepage on/off, step."""
    main = [dict(share=s, demand=d, seed=k, p=p, r=r, seepage=True, step=0.2)
            for k in SEEDS for s in SHARES for d in DEMANDS for p, r in CONTROLLERS]
    counter = [dict(share=s, demand=1800, seed=k, p=p, r='R0', seepage=False, step=0.2)
               for k in SEEDS for s in SHARES for p in ('P0', 'P2')]
    step = [dict(share=s, demand=1800, seed=k, p='P0', r='R0', seepage=True, step=0.1)
            for k in (1, 2) for s in (0.1, 0.7)]
    if study == 'smoke':
        return [j for j in main if j['seed'] == 1 and j['share'] == 0.7
                and j['demand'] == 1800 and j['r'] == 'R0'][:3] + counter[4:5]
    return dict(all=main + counter + step, controllers=main,
                counterfactual=counter, timestep=step)[study]


def job_id(j):
    return (f"s{int(j['share'] * 100):02d}_d{j['demand']}_k{j['seed']:02d}_{j['p']}{j['r']}"
            f"{'' if j['seepage'] else '_noseep'}{'' if j['step'] == 0.2 else '_dt01'}")


class Observer:
    """Records queue discharge (fixed-time runs) and two-wheeler passes."""

    def __init__(self, sumo, scenario, controllers):
        self.sumo, self.s = sumo, scenario
        self.queued_vehicles = controllers.queued_vehicles
        n = scenario.intersections
        self.east = {j: controllers.approach_edge(j) for j in range(1, n + 1)}
        west = {j: f'J{j + 1}_J{j}' if j < n else f'E_J{n}' for j in range(1, n + 1)}
        self.mainline = list(self.east.values()) + list(west.values())
        self.length = {e: sumo.lane.getLength(e + '_0') for e in self.mainline}
        self.links = {}
        for j, edge in self.east.items():
            groups = sumo.trafficlight.getControlledLinks(f'J{j}')
            self.links[j] = [i for i, g in enumerate(groups)
                             if any(l and l[0].startswith(edge + '_') for l in g)]
        self.was_green = {j: True for j in self.east}   # ignore green at t = 0
        self.open, self.queues = [], []
        self.kind, self.order = {}, {}
        self.passes, self.entries = 0, set()

    def step(self, now):
        for j, edge in self.east.items():
            state = self.sumo.trafficlight.getRedYellowGreenState(f'J{j}')
            green = any(state[i] in 'gG' for i in self.links[j])
            if green and not self.was_green[j]:
                self.onset(j, edge, now)
            self.was_green[j] = green
        still = []
        for q in self.open:
            q['ids'] &= set(self.sumo.edge.getLastStepVehicleIDs(self.east[q['junction']]))
            if q['ids']:
                still.append(q)
            else:
                q['clear_s'] = round(now - q['onset'], 2)
                del q['ids']
                self.queues.append(q)
        self.open = still

    def onset(self, j, edge, now):
        q = [v for v in self.queued_vehicles(self.sumo, [edge]) if v[1] != 'ambulance']
        if not q:
            return
        rec = dict(junction=j, onset=round(now, 2), n=len(q),
                   extent=round(max(v[3] for v in q), 2),
                   offset_tw=sum(v[1] == 'two_wheeler' and abs(v[2]) > 0.35 for v in q),
                   ids={v[0] for v in q})
        for c in ('two_wheeler', 'car', 'auto', 'bus', 'truck'):
            rec[c] = sum(v[1] == c for v in q)
        self.open.append(rec)

    def sample_passes(self):
        """Once per second: two-wheeler overtakes a near-stationary vehicle in its lane."""
        sumo, order = self.sumo, {}
        for edge in self.mainline:
            for k in range(self.s.lanes_per_direction):
                bikes, others = [], []
                for v in sumo.lane.getLastStepVehicleIDs(f'{edge}_{k}'):
                    kind = self.kind.get(v) or self.kind.setdefault(v, sumo.vehicle.getTypeID(v))
                    pos = sumo.vehicle.getLanePosition(v)
                    if kind == 'two_wheeler':
                        bikes.append((v, pos))
                        self.entries.add((v, edge))
                    elif kind != 'ambulance':
                        others.append((v, pos, sumo.vehicle.getSpeed(v)))
                for b, bp in bikes:
                    for o, op, speed in others:
                        key = (b, o, edge, k)
                        order[key] = bp > op
                        if order[key] and self.order.get(key) is False and speed < 2.0:
                            self.passes += 1
        self.order = order


def run(j):
    import libsumo as sumo
    import build_network, config, controllers, generate_demand
    out = RAW / f'{job_id(j)}.json'
    if out.exists():
        return out.name, 0.0
    began = time.time()
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        generate_demand.BUILD = tmp
        level = f"d{j['demand']}"
        config.FLOW_VPH_PER_DIRECTION[level] = j['demand']
        original = dict(config.VEHICLE_TYPES['two_wheeler'])
        if not j['seepage']:
            config.VEHICLE_TYPES['two_wheeler'].update(
                {k: config.VEHICLE_TYPES['car'][k] for k in LATERAL})
        s = replace(config.Scenario(), two_wheeler_share=j['share'], flow_level=level,
                    seed=j['seed'], duration_s=DEMAND_END, clearance_s=SIM_END - DEMAND_END,
                    ev_depart_s=ev_departure(j['seed']), step_s=j['step'])
        try:
            generate_demand.generate_routes(s)
        finally:
            config.VEHICLE_TYPES['two_wheeler'].clear()
            config.VEHICLE_TYPES['two_wheeler'].update(original)
        sumo.start(['sumo', '-n', str(HERE / 'data' / 'corridor.net.xml'),
                    '-r', str(tmp / 'demand.rou.xml'), '--step-length', str(j['step']),
                    '--lateral-resolution', str(s.lateral_resolution_m), '--seed', str(j['seed']),
                    '--time-to-teleport', '-1', '--collision.action', 'warn',
                    '--no-step-log', 'true', '--no-warnings', 'true', '--end', str(SIM_END),
                    '--tripinfo-output', str(tmp / 'trips.xml'),
                    '--tripinfo-output.write-unfinished', 'true',
                    '--tripinfo-output.write-undeparted', 'true',
                    '--statistic-output', str(tmp / 'stats.xml')])
        try:
            ctrl = controllers.Controller(sumo, s, j['p'], j['r'])
            obs = Observer(sumo, s, controllers) if j['p'] == 'P0' else None
            per_second = round(1 / j['step'])
            for i in range(round(SIM_END / j['step'])):
                sumo.simulationStep()
                now = sumo.simulation.getTime()
                ctrl.step(now)
                if obs:
                    obs.step(now)
                    if i % per_second == 0:
                        obs.sample_passes()
        finally:
            sumo.close()
        ev, groups, counts = None, {'mainline': [], 'cross': []}, dict(unfinished=0, undeparted=0)
        with open(tmp / 'departures.csv') as f:
            next(f)
            planned = {r[0]: (float(r[1]), r[2]) for r in (l.strip().split(',') for l in f)}
        trips = {t.get('id'): t for t in ET.parse(tmp / 'trips.xml').getroot().iter('tripinfo')}
        for v, (due, route) in planned.items():
            t = trips.get(v)
            if v == 'EV_001':
                ev = dict(time_loss=float(t.get('timeLoss')), depart_delay=float(t.get('departDelay')),
                          duration=float(t.get('duration')), finished=float(t.get('arrival')) >= 0,
                          depart=due, stops=ctrl.ev_stop_count)
                continue
            if not s.ev_depart_s - 60 <= due <= s.ev_depart_s + 180:
                continue
            if t is None or float(t.get('depart')) < 0:
                counts['undeparted'] += 1
                delay = SIM_END - due
            else:
                counts['unfinished'] += float(t.get('arrival')) < 0
                delay = float(t.get('timeLoss')) + float(t.get('departDelay'))
            groups['mainline' if route in ('east', 'west') else 'cross'].append(delay)
        safety = ET.parse(tmp / 'stats.xml').getroot().find('safety')
        rec = dict(j, id=job_id(j), ev=ev, vehicles=len(planned) - 1, window=counts,
                   delay={k: [len(v), sum(v) / len(v)] for k, v in groups.items()},
                   collisions=int(safety.get('collisions')),
                   emergency_braking=int(safety.get('emergencyBraking')),
                   events=[[round(e[0], 2), e[1], e[2], e[5]] for e in ctrl.events])
        if obs:
            rec.update(queues=obs.queues, queues_censored=len(obs.open),
                       passes=obs.passes, tw_approaches=len(obs.entries))
    RAW.mkdir(parents=True, exist_ok=True)
    part = out.with_suffix('.part')
    part.write_text(json.dumps(rec))
    part.rename(out)
    return out.name, time.time() - began


def safe_run(j):
    try:
        sys.stdout = open(os.devnull, 'w')
        return (*run(j), None)
    except Exception:
        return job_id(j), 0.0, traceback.format_exc()


def build_net():
    import build_network, config
    build_network.BUILD = HERE / 'data'
    build_network.generate_network(config.Scenario())


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--study', default='all',
                    choices=['all', 'controllers', 'counterfactual', 'timestep', 'smoke'])
    ap.add_argument('--workers', type=int, default=os.cpu_count())
    a = ap.parse_args()
    if not (HERE / 'data' / 'corridor.net.xml').exists():
        build_net()
    todo, failed = jobs(a.study), 0
    with mp.get_context('spawn').Pool(a.workers, maxtasksperchild=1) as pool:
        for i, (name, sec, err) in enumerate(pool.imap_unordered(safe_run, todo), 1):
            failed += err is not None
            if err:
                print('FAILED', name, err, flush=True)
            elif sec and (i % 20 == 0 or a.study == 'smoke'):
                print(f'{i}/{len(todo)} {name} {sec:.1f}s', flush=True)
    print(f'finished {len(todo)} jobs, {failed} failed')
    sys.exit(bool(failed))
