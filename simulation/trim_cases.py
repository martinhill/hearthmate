"""Trim mode on scripted glass temperature traces: when a decline below the target backs off and
when it is the coal stage. The traces are open loop (the vent doesn't change them), which is
enough for the decision logic.

    uv run --project ../marimo python trim_cases.py
"""
import os, sys
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'firmware'))
import logging; logging.basicConfig(level=logging.WARNING, format="%(message)s")
from temperature_target import TemperatureTargetFunction

DT = 10  # s between samples


class Clock:
    t = 0.0
    def __call__(self):
        return self.t


def trace(points):
    "Piecewise linear temperature from [(minute, degC), ...]"
    def temp(t):
        m = t / 60
        for (m0, T0), (m1, T1) in zip(points, points[1:]):
            if m <= m1:
                return T0 + (T1 - T0) * (m - m0) / (m1 - m0)
        return points[-1][1]
    return temp


def run(points, minutes, manual=(), regulate="trim"):
    """Feed the trace; manual is [(minute, position)] hand moves. Returns the controller and the
    (minute, phase) transitions"""
    clock = Clock()
    ctl = TemperatureTargetFunction(target=300, time_range=2700, time_func=clock, regulate=regulate)
    ctl.start(0.0)
    temp, moves, phases = trace(points), list(manual), []
    while clock.t < minutes * 60:
        if moves and clock.t >= moves[0][0] * 60:
            ctl.adjust(moves.pop(0)[1])
        ctl.update_temperature(temp(clock.t))
        if not phases or phases[-1][1] != ctl.phase:
            phases.append((round(clock.t / 60, 1), ctl.phase))
        clock.t += DT
    return ctl, phases


# 24 Oct 2026: cold start, 300C at 19.5 min, the guard closed the vent by 24 min and held it
# closed over the target until the fuel ran down at 3.4C/min
OCT24 = [(0, 22), (7.5, 150), (19.5, 300), (24, 309), (38, 315), (48, 317), (55, 298), (85, 200)]
# A hot reload that overshoots: the guard closes hard, and the fire sags within minutes
OVERSHOOT = [(0, 150), (5, 240), (12, 330), (16, 335), (24, 270), (40, 220)]
# Closed by hand while the young fire is still climbing, which then sags
EARLY_CLOSE = [(0, 22), (7.5, 150), (14, 235), (17, 240), (30, 200)]
# 21 Dec 2026: cold start (38C), modest load peaks at 238C at 40 min under routine closing and
# burns down into coals; must not yank the vent open by -0.25 to "rescue" exhausted fuel
COLD_SHORT = [(0, 38), (13, 110), (20, 150), (38, 238), (45, 232), (65, 200)]
# 21 Dec 2026 evening: reload catches at 14 min, climbs to 190C by 27 min, then levels off at
# 190-200C for 24 min; low-temp plateau (<210C) tries one back-off, then flags stalled
PLATEAU_STALL = [(0, 115), (4, 101), (11, 105), (14, 130), (18, 170), (27, 190), (38, 191), (48, 200)]
# Mid-temp plateau (225C >= 210C, still below target - coals_margin): stalls directly, no back-off
MID_PLATEAU_STALL = [(0, 120), (10, 195), (20, 225), (45, 226)]
# 30 Dec 2026 overnight big logs: slow reload catches at 11 min (142C), plateaus at 160-164C,
# must halt closing and back off automatically instead of choking the vent shut
DEC30_BIG_LOGS = [(0, 136), (4, 123), (11, 145), (16, 155), (23, 160), (33, 164), (45, 168)]

CASES = [
    ("guard holding a closed vent, then burn-out: coals", OCT24, 85, (), "coals", 0),
    ("closed by hand after the peak: coals", OCT24, 85, [(60, 0.75), (62, 1.0)], "coals", 0),
    ("guard closing hard, fire sags soon after: back-off", OVERSHOOT, 40, (), None, 1),
    ("closed by hand before the peak, fire sags: back-off", EARLY_CLOSE, 30, [(14, 0.6)], None, 1),
    ("low-temp plateau (<210C): one back-off then stalled", PLATEAU_STALL, 48, (), "stalled", 1),
    ("mid-temp plateau (225C): stalled, no back-off", MID_PLATEAU_STALL, 45, (), "stalled", 0),
    ("30 Dec big logs low-temp plateau (163C): back-off", DEC30_BIG_LOGS, 45, (), "stalled", 1),
]
ADAPTIVE_ONLY_CASES = [
    ("cold-start load peaks below target after routine close: no back-off", COLD_SHORT, 65, [(13, 0.24)], "stalled", 0),
]


def main():
    failed = 0
    total = 0
    for regulate in ("trim", "adaptive"):
        cases = CASES + (ADAPTIVE_ONLY_CASES if regulate == "adaptive" else [])
        for name, points, minutes, manual, phase, rescues in cases:
            ctl, phases = run(points, minutes, manual, regulate=regulate)
            ok = ctl.rescues >= rescues if rescues else ctl.rescues == 0
            ok = ok and (phase is None or ctl.phase == phase)
            failed += not ok
            total += 1
            print(f"{'ok  ' if ok else 'FAIL'} [{regulate:8s}] {name}: rescues={ctl.rescues} "
                  + " ".join(f"{m}:{p}" for m, p in phases))
    print(f"{total - failed}/{total} checks passed")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
