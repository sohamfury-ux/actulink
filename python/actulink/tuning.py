"""Gain-tuning helpers: run a position step and compute standard response metrics."""
from __future__ import annotations

import time
from typing import Dict, List, Tuple

Trace = List[Tuple[float, float]]


def analyze(trace: Trace, start: float, target: float, band: float = 0.02) -> Dict[str, float]:
    amp = target - start
    t = [s[0] for s in trace]
    y = [(s[1] - start) / amp for s in trace]
    t10 = next((ti for ti, yi in zip(t, y) if yi >= 0.1), t[-1])
    t90 = next((ti for ti, yi in zip(t, y) if yi >= 0.9), t[-1])
    outside = [ti for ti, yi in zip(t, y) if abs(yi - 1.0) > band]
    return {
        "rise_time": t90 - t10,
        "overshoot_pct": max(0.0, (max(y) - 1.0) * 100.0),
        "settling_time": outside[-1] if outside else 0.0,
        "steady_state_error": abs(1.0 - y[-1]) * abs(amp),
    }


def step_response(act, amplitude: float = 0.5, duration: float = 1.0, rate_hz: float = 200.0):
    """Step the actuator by `amplitude` rad from where it is. Returns (trace, target, metrics)."""
    start = act.state().position
    target = start + amplitude
    act.enable()
    trace: Trace = []
    t0 = time.monotonic()
    act.set_position(target)
    while (t := time.monotonic() - t0) < duration:
        trace.append((t, act.state().position))
        time.sleep(1.0 / rate_hz)
    return trace, target, analyze(trace, start, target)
