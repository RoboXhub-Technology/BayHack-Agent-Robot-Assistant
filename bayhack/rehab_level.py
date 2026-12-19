"""Translate v0 level requests into game state. Only the local game can move the arm."""
import time

from .rehab_stop import StopRequested


def _index(value):
    return type(value) is int and 0 < value <= 2**53 - 1


class LevelSession:
    """One outstanding point, scoped to a single successful WebSocket handshake."""

    def __init__(self, link, start=None):
        self.link = link
        self.start = start  # None for camera-only. Never supplied by the network.
        self._reset(None)

    def _reset(self, epoch):
        self.epoch = epoch
        self.level_id = self.point = None
        self.total = self.score = 0
        self.returning = self.arrived = False

    @property
    def phase(self):
        if self.epoch is None:
            return "offline"
        if self.returning:
            return "clear"
        if self.level_id is None:
            return "level"
        if self.point is None:
            return "complete" if self.score == self.total else "point"
        return "align" if self.arrived else "clear"

    def _accept(self, cmd, name, moving):
        """Return a rejection reason or None. Never read a motion target from JSON."""
        action = cmd["action"]
        stale = abs(time.time_ns() // 1_000_000 - cmd["ts"]) > 30_000
        if action == "stop_level":
            # Never delay a stop because PC and Jetson clocks disagree. An
            # interrupted trajectory has no verified origin for a return leg.
            active = self.level_id is not None or self.returning
            self.level_id = self.point = None
            self.arrived = False
            self.returning = (active and not moving and not stale
                              and self.start is not None and name != self.start)
            return None
        if moving:
            return "moving"
        if action not in ("start_level", "restart_level", "next_point"):
            return "unknown_action"
        if stale:
            return "expired_or_clock_skew"
        if cmd.keys() - {"type", "seq", "ts", "action", "level_id", "total_points", "point_id"}:
            return "unsupported_fields"
        if action == "start_level":
            if self.level_id is not None or self.returning:
                return "level_busy"
            if (not _index(cmd.get("level_id")) or not _index(cmd.get("total_points"))
                    or "point_id" in cmd):
                return "invalid_level"
            self.level_id, self.total = cmd["level_id"], cmd["total_points"]
        elif self.level_id is None:
            return "no_level"
        elif "level_id" in cmd and (not _index(cmd["level_id"]) or cmd["level_id"] != self.level_id):
            return "wrong_level"
        elif action == "next_point":
            if self.point is not None:
                return "point_busy"
            if (not _index(cmd.get("point_id")) or cmd["point_id"] != self.score + 1
                    or cmd["point_id"] > self.total or "total_points" in cmd):
                return "unexpected_point"
            # One request can wait for an attended return to the start.
            self.point = cmd["point_id"]
            self.arrived = False
            return None
        elif "point_id" in cmd or ("total_points" in cmd and
                                   (not _index(cmd["total_points"]) or cmd["total_points"] != self.total)):
            return "invalid_restart"
        self.returning = self.start is not None and name != self.start
        self.score = 0
        self.point = None
        self.arrived = False
        return None

    def poll(self, name, *, moving):
        """True means discard every previous selection, dwell and operator click."""
        epoch, commands = self.link.drain()
        changed = epoch != self.epoch
        if changed:
            self._reset(epoch)
            if moving:
                raise StopRequested("换姿期间康复系统连接中断，撤销当前动作")
        stopping = any(c["action"] == "stop_level" for c in commands)
        for cmd in commands:
            if stopping and cmd["action"] != "stop_level":
                reason = "stop_pending"
            else:
                reason = self._accept(cmd, name, moving)
            if reason:
                queued = self.link.reply(epoch, cmd, False, reason)
            else:
                changed = True
                status = "accepted"
                if moving:
                    status = "cancel_requested"
                elif self.returning:
                    status = "return_pending"
                elif self.point is not None and self.start is not None:
                    status = "operator_pending"
                mode = "camera" if self.start is None else "live"
                queued = self.link.reply(epoch, cmd, True, status=status, mode=mode)
                if queued:
                    print(f"收到 {cmd['action']}，进度 {self.score}/{self.total}，"
                          f"目标点 {self.point or '—'}，{status}。", flush=True)
            if not queued:
                self._reset(None)
                if moving:
                    raise StopRequested("换姿期间无法发送关卡应答")
                return True
        if stopping and moving:
            raise StopRequested("收到 stop_level，撤销当前动作，不自动回位")
        return changed

    def reached(self, name):
        """Called only after the actual Action and independent position checks."""
        if self.returning:
            self.returning = name != self.start
        elif self.point is not None:
            self.arrived = True
        else:
            raise ValueError("换姿后没有对应的关卡目标")

    def hit(self, palm_depth_mm):
        if self.point is None or self.returning or (self.start is not None and not self.arrived):
            raise ValueError("当前点未到位，无法上报命中")
        depth_m = None if palm_depth_mm is None else palm_depth_mm / 1000.
        if not self.link.touch(self.epoch, self.point, depth_m):
            self._reset(None)
            return False
        self.score, self.point = self.point, None
        self.arrived = False
        return True
