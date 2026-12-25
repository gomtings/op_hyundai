#!/usr/bin/env python3
"""
Camera offset report, run on the device (or anywhere the route's rlogs are):

  camera_offset_report.py log [--since "12-24 19:00"]   automatic offset lines from swaglog (10 s apart)
  camera_offset_report.py segments ROUTE                 per segment: speed, learning time, camera position, torque
  camera_offset_report.py timeline ROUTE [--step 15]     camera position and gaps to the lane lines over time
  camera_offset_report.py stops ROUTE                    camera position in the last 15 s before each stop

ROUTE is the folder name without the segment number, e.g. 00000487--129366b5dd (a prefix such as 00000487 works).
segments, timeline and stops replay CameraOffsetAuto on the logged model output, starting from the values stored when
the route began, so the offset they show is the one modeld applied. Camera position: right of the lane center = +.
Times are shown in UTC+9 unless --tz says otherwise.
"""
import argparse
import datetime as dt
import glob
import json
import os
import re

import numpy as np

from openpilot.sunnypilot.modeld_v2.camera_offset_auto import (CameraOffsetAuto, LANE_WIDTH, MAX_STEER_ANGLE, MIN_LANE_PROB,
                                                               MIN_SPEED)

REALDATA = "/data/media/0/realdata"
SWAGLOG = "/data/log"
CAR_WIDTH = 1.89  # m, Ioniq 5


def segments_of(route):
  paths = glob.glob(os.path.join(REALDATA, f"{route}*--*"))
  names = {os.path.basename(p).rsplit("--", 1)[0] for p in paths}
  if len(names) != 1:
    raise SystemExit(f"route {route!r} matches {sorted(names) or 'nothing'}")
  return sorted(paths, key=lambda p: int(p.rsplit("--", 1)[1]))


def rlog_of(seg):
  for name in ("rlog.zst", "rlog"):
    if os.path.exists(os.path.join(seg, name)):
      return os.path.join(seg, name)
  return None


def wall(nanos, tz):
  return dt.datetime.fromtimestamp(nanos * 1e-9, dt.timezone(dt.timedelta(hours=tz))).strftime("%m-%d %H:%M:%S")


class Replay:
  """Feeds a route's messages through CameraOffsetAuto the way CameraOffsetHelper does."""
  def __init__(self, route):
    from openpilot.tools.lib.logreader import LogReader
    self.LogReader = LogReader
    self.segs = segments_of(route)
    self.auto = None
    self.applied = 0.0
    self.wall_offset = None  # wall nanos minus logMonoTime

  def _start(self, init):
    params = {e.key: e.value for e in init.params.entries}
    def num(key, fallback):
      try:
        v = float(params[key])
        return v if np.isfinite(v) else fallback
      except (KeyError, ValueError):
        return fallback
    manual = num("CameraOffset", 0.0)
    learned = num("CameraOffsetLearned", manual)
    self.auto = CameraOffsetAuto(learned, num("CameraOffsetTarget", 0.2), num("CameraOffsetLearnedHigh", learned))
    self.applied = self.auto.offset
    self.start = (*self.auto.offsets, self.auto.target)
    self.auto_on = params.get("CameraOffsetAuto", b"0") == b"1"

  def frames(self):
    """Yields (seg_number, t_mono, wall_nanos, sample dict) for every modelV2 with lane lines."""
    cs = cc = cal = None
    last_t, n = None, 0
    for seg in self.segs:
      path = rlog_of(seg)
      if path is None:
        continue
      seg_n = int(seg.rsplit("--", 1)[1])
      for m in self.LogReader(path):
        w = m.which()
        if w == "initData":
          if self.auto is None:
            self._start(m.initData)
          if self.wall_offset is None and m.initData.wallTimeNanos > 1.6e18:
            self.wall_offset = m.initData.wallTimeNanos - m.logMonoTime
        elif w == "gpsLocationExternal" and self.wall_offset is None and m.gpsLocationExternal.unixTimestampMillis > 1.6e12:
          self.wall_offset = m.gpsLocationExternal.unixTimestampMillis * 1_000_000 - m.logMonoTime
        elif w == "carState":
          cs = m.carState
        elif w == "carControl":
          cc = m.carControl
        elif w == "liveCalibration":
          cal = m.liveCalibration
        elif w == "modelV2" and cs is not None and cc is not None and self.auto is not None:
          md = m.modelV2
          L, P = md.laneLines, md.laneLineProbs
          if len(L) != 4 or len(P) != 4 or len(L[1].y) == 0:
            continue
          t = m.logMonoTime * 1e-9
          step = min(t - last_t, 0.2) if last_t else 0.05
          last_t = t
          n += 1
          if n % 5 == 0:  # modeld moves the applied offset 10% toward the setting on each calibration update (~4 Hz)
            self.applied = 0.9 * self.applied + 0.1 * self.auto.offset
          ly, ry = L[1].y[0], L[2].y[0]
          calibrated = cal is None or str(cal.calStatus) == "calibrated"
          blinker = cs.leftBlinker or cs.rightBlinker
          ok = self.auto.update(step, self.applied, ly, ry, P[1], P[2], cs.vEgo, cc.latActive, cs.steeringAngleDeg, blinker,
                                str(md.meta.laneChangeState) != "off", cs.steeringTorque, cs.steeringPressed, calibrated)
          lines_ok = min(P[1], P[2]) > MIN_LANE_PROB and LANE_WIDTH[0] < ry - ly < LANE_WIDTH[1]
          yield seg_n, t, (m.logMonoTime + self.wall_offset) if self.wall_offset else None, dict(
            v=cs.vEgo, lat=cc.latActive, ok=ok, manual=self.auto.manual, lines_ok=lines_ok, calibrated=calibrated,
            straight=cs.vEgo > MIN_SPEED and abs(cs.steeringAngleDeg) < MAX_STEER_ANGLE and not blinker,
            camera=-(ly + ry) / 2 - self.applied, left=ly + self.applied, right=ry + self.applied, width=ry - ly,
            torque=cs.steeringTorque, offset=self.auto.offset, target=self.auto.target)


def med(x, fmt="+.2f"):
  return format(float(np.median(x)), fmt) if len(x) else "  -  "


def cmd_log(args):
  rows = []
  for path in glob.glob(os.path.join(SWAGLOG, "swaglog.*")):
    try:
      f = open(path, errors="ignore")
    except FileNotFoundError:  # swaglog rotated it away while we were reading (onroad)
      continue
    with f:
      for line in f:
        if "camera_offset" not in line:
          continue
        try:
          d = json.loads(line)
        except ValueError:
          continue
        msg = d.get("msg$s") or d.get("msg")
        if isinstance(msg, str) and "camera_offset" in msg:
          rows.append((d.get("created", 0.0), msg))
  rows.sort()
  for created, msg in rows:
    t = wall(created * 1e9, args.tz)
    if args.since and t < args.since:
      continue
    if " auto " not in msg and "auto position" not in msg:
      print(t, msg[:160])
      continue
    g = lambda k: (re.search(rf"\b{k}=([^ ]+)", msg) or [None, "-"])[1]
    print(t, "offset", g("actual"), "camera", g("position"), "target", g("target"), "torque", g("torque"),
          "valid", g("valid"), "manual", g("manual"), "valid_time", g("valid_time"), "outliers", g("outliers"))


def cmd_segments(args):
  r = Replay(args.route)
  stats = {}
  for seg, _, _, s in r.frames():
    st = stats.setdefault(seg, dict(n=0, v=[], lat=0, ok=0, manual=0, weak=0, uncal=0, cam=[], tq=[]))
    st["n"] += 1
    st["v"].append(s["v"])
    st["lat"] += s["lat"]
    st["uncal"] += not s["calibrated"]
    if s["straight"] and not s["lines_ok"]:
      st["weak"] += 1
    if s["ok"]:
      st["ok"] += 1
      st["manual"] += s["manual"]
      st["cam"].append(s["camera"])
      st["tq"].append(s["torque"])
    st["end"] = (s["offset"], s["target"])
  if r.auto is not None:
    print(f"start: city {r.start[0]:+.3f} highway {r.start[1]:+.3f} target {r.start[2]:.3f}")
  for seg, st in sorted(stats.items()):
    print(f"seg {seg:>2} v={np.median(st['v']) * 3.6:5.1f}km/h lat={st['lat'] / st['n']:4.0%} learn={st['ok'] / 20:5.1f}s "
          f"(manual {st['manual'] / 20:4.1f}s) weak lines={st['weak'] / 20:4.0f}s uncal={st['uncal'] / 20:3.0f}s "
          f"camera={med(st['cam'])} torque={med(st['tq'], '+.0f')} -> offset={st['end'][0]:+.3f} target={st['end'][1]:.3f}")
  if r.auto is not None:
    print(f"end: city {r.auto.offsets[0]:+.3f} highway {r.auto.offsets[1]:+.3f} target {r.auto.target:.3f} "
          f"outliers skipped {r.auto.outliers}"
          + ("" if r.auto_on else "  (auto mode was OFF on this route: replay only)"))


def cmd_timeline(args):
  r = Replay(args.route)
  win, start, last_wall = [], None, None
  def flush():
    if not win:
      return
    a = {k: np.array([w[k] for w in win]) for k in win[0]}
    good = a["lines_ok"]
    head = f"{wall(last_wall, args.tz)[6:] if last_wall else '--:--:--'} v={np.median(a['v']) * 3.6:4.0f} lat={a['lat'].mean():4.0%} " \
           f"offset={a['offset'][-1]:+.3f}"
    if good.sum() < 20:
      print(head, " (lane lines unclear)")
      return
    body_center = -a["target"][-1]  # the camera sits `target` right of the car centerline
    cam = a["camera"][good]
    gap_l = (body_center - CAR_WIDTH / 2) - a["left"][good]
    gap_r = a["right"][good] - (body_center + CAR_WIDTH / 2)
    print(head, f"camera={med(cam)} body={float(np.median(cam)) - a['target'][-1]:+.2f} gapL={med(gap_l, '.2f')} "
                f"gapR={med(gap_r, '.2f')} width={med(a['width'][good], '.2f')} torque={med(a['torque'], '+4.0f')} "
                f"learn={a['ok'].mean():4.0%}")
  for _, t, w, s in r.frames():
    start = start if start is not None else t
    if win and int((t - start) // args.step) != int((t - start - 0.05) // args.step):
      flush()
      win = []
    win.append(s)
    last_wall = w
  flush()


def cmd_stops(args):
  r = Replay(args.route)
  buf, moving = [], False
  for _, t, w, s in r.frames():
    buf.append((t, s))
    buf = [b for b in buf if t - b[0] < 15]
    if s["v"] > 25 / 3.6:
      moving = True
    if moving and s["v"] < 0.3:
      moving = False
      seen = [b[1] for b in buf if b[1]["v"] > 1 / 3.6]
      if not seen:
        continue
      good = [x for x in seen if x["lines_ok"]]
      half = len(good) // 2
      print(f"stop {wall(w, args.tz) if w else '?'} lat={np.mean([x['lat'] for x in seen]):4.0%} lines ok={len(good) / len(seen):4.0%} "
            f"camera early={med([x['camera'] for x in good[:half]])} late={med([x['camera'] for x in good[half:]])} "
            f"offset={s['offset']:+.3f} torque={med([x['torque'] for x in seen], '+.0f')}")


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--tz", type=float, default=9.0, help="hours from UTC for printed times")
  sub = ap.add_subparsers(dest="cmd", required=True)
  p = sub.add_parser("log")
  p.add_argument("--since", help='only lines at or after "MM-DD HH:MM"')
  for name in ("segments", "timeline", "stops"):
    p = sub.add_parser(name)
    p.add_argument("route")
    if name == "timeline":
      p.add_argument("--step", type=float, default=15.0, help="seconds per row")
  args = ap.parse_args()
  {"log": cmd_log, "segments": cmd_segments, "timeline": cmd_timeline, "stops": cmd_stops}[args.cmd](args)


if __name__ == "__main__":
  main()
