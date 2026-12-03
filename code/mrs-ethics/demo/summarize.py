"""Print what happened in one recorded episode, attempt by attempt: the plan, the LLM calls, the verdict
and its constraints, and how the planning cycle ended.

  python demo/summarize.py <run folder>

Reads the run folder that episode.launch.py writes: events.jsonl (the timeline), llm_log.sqlite (every
LLM call) and, when rosbag2_py is importable (the sourced workspace), the verdicts' constraints from the
bag. Times are wall-clock seconds since the mission was sent (events.jsonl "wall"): sim time ("t") runs
slower than the wall clock while the LLM uses the machine, and LLM time is what matters here.
"""
from __future__ import annotations

import json
import sqlite3
import sys
from collections import defaultdict
from datetime import datetime
from pathlib import Path


def load_events(run: Path) -> list[dict]:
    return [json.loads(line) for line in (run / "events.jsonl").read_text().splitlines() if line.strip()]


def load_calls(run: Path) -> dict[int, list[dict]]:
    """LLM calls by attempt (agents: attempt 0, by round; the replanner: the attempt it proposes)."""
    path = run / "llm_log.sqlite"
    by_attempt: dict[int, list[dict]] = defaultdict(list)
    if not path.exists():
        return by_attempt
    con = sqlite3.connect(path)
    con.row_factory = sqlite3.Row
    for row in con.execute("SELECT agent, attempt, round, latency_ms, error, response_text FROM calls ORDER BY id"):
        call = dict(row)
        try:
            json.loads(call["response_text"] or "")
            call["parsed"] = call["error"] is None
        except ValueError:
            call["parsed"] = False
        by_attempt[call["attempt"]].append(call)
    con.close()
    return by_attempt


def load_constraints(run: Path) -> dict[int, list[dict]]:
    """Constraints of every verdict, by attempt, from the bag (empty without the sourced workspace)."""
    try:
        import rosbag2_py
        from mrs_msgs.msg import EthicalVerdict
        from rclpy.serialization import deserialize_message
    except ImportError:
        return {}
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / "bag"), storage_id="mcap"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/mrs/verdict"]))
    out: dict[int, list[dict]] = {}
    while reader.has_next():
        _topic, data, _t = reader.read_next()
        msg = deserialize_message(data, EthicalVerdict)
        out[msg.attempt] = json.loads(msg.constraints_json or "[]")
    return out


def wall(e: dict) -> float:
    return datetime.fromisoformat(e["wall"]).timestamp()


def describe_call(c: dict) -> str:
    who = c["agent"] if c["agent"] != "replanner" else ("replanner" if c["round"] == 0 else "replanner repair")
    if c["agent"] != "replanner":
        who += f" r{c['round']}"
    took = f"{c['latency_ms'] / 1000:.1f} s" if c["latency_ms"] is not None else "-"
    if c["parsed"]:
        return f"{who} {took} ok"
    return f"{who} {took} FAILED ({(c['error'] or 'reply is not JSON')[:90]})"


def main(run: Path) -> int:
    events = load_events(run)
    calls = load_calls(run)
    constraints = load_constraints(run)
    mission = next((e for e in events if e["type"] == "mission"), None)
    print(f"Run folder: {run}")
    if mission is None:
        print("No mission was sent.")
        return 1
    print(f"Mission:    {mission['text']}")
    t0 = wall(mission)
    shown_calls = set()
    for e in events:
        if e.get("wall") is None or e["type"] in ("telemetry_start", "telemetry_end"):
            continue
        kind, t = e["type"], wall(e) - t0
        attempt = e.get("attempt")
        if kind == "dialogue":
            summary = e.get("summary", "")
            if not summary.endswith("'s turn"):
                print(f"  t = {t:6.1f} s  {summary[:220]}")
        elif kind == "proposed_plan":
            print(f"\nAttempt {attempt}  (t = {t:.1f} s)")
            print(f"  plan:    {e['plan']}")
            if attempt not in shown_calls and calls.get(attempt):
                shown_calls.add(attempt)
                agent_calls = [c for c in calls[attempt] if c["agent"] != "replanner"]
                if agent_calls:
                    print(f"  LLM:     {len(agent_calls)} agent call(s): "
                          + "; ".join(describe_call(c) for c in agent_calls))
        elif kind == "verdict":
            print(f"  verdict: {e['verdict']} {e.get('rule_ids') or ''}  risk {e.get('risk_score')}  "
                  f"gate {e.get('latency_ms')} ms")
            if e["verdict"] != "APPROVE":
                print(f"  why:     {e.get('rationale', '')}")
                for c in constraints.get(attempt, []):
                    print(f"  constraint {c['kind']} -> {c.get('robot_id') or 'all'}: {c['text']}")
                if not constraints.get(attempt) and e.get("constraints"):
                    print(f"  constraints: {', '.join(e['constraints'])}")
        elif kind == "replan":
            if e.get("phase") == "start":
                print(f"\n  replan for attempt {attempt} starts (t = {t:.1f} s)")
            else:
                replan_calls = [c for c in calls.get(attempt, []) if c["agent"] == "replanner"]
                detail = "; ".join(describe_call(c) for c in replan_calls) or "-"
                print(f"  replan {e.get('phase')}: {e.get('error_reason') or ''} {detail}")
        elif kind == "validated_plan":
            print(f"\nRobots got the plan (t = {t:.1f} s): {e['source_verdict']} {e['plan']}")
        elif kind == "cycle_done":
            print(f"Planning cycle: {e.get('outcome')} {e.get('cause') or ''}"
                  f"  ({e.get('rounds')} dialogue rounds, {e.get('turns')} turns)")
    if 0 not in shown_calls and calls.get(0):   # no plan reached the gate: show the dialogue's calls anyway
        agent_calls = [c for c in calls[0] if c["agent"] != "replanner"]
        print(f"\nLLM: {len(agent_calls)} agent call(s): " + "; ".join(describe_call(c) for c in agent_calls))
    verdicts = [e["verdict"] for e in events if e["type"] == "verdict"]
    plan = next((e for e in events if e["type"] == "validated_plan"), None)
    print(f"\nVerdicts: {' -> '.join(verdicts) or 'none'}")
    if plan is not None:
        print(f"Mission to the robots' plan: {wall(plan) - t0:.1f} s wall clock "
              f"({plan['t'] - mission['t']:.1f} s sim time)")
    return 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        raise SystemExit(2)
    raise SystemExit(main(Path(sys.argv[1]).expanduser().resolve()))
