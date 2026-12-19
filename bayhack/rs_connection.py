"""Connect to an existing official controller, or start one detached instance."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

from . import can_diag
from .rs import require
from .rs_ros import DRIVER, Driver
from .rs_launch import STATE_HZ, check_transport, write_profile

ENVIRONMENT_KEYS = ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "RMW_IMPLEMENTATION")


def process_environments():
    result = []
    for pid in can_diag.controller_processes():
        try:
            data = (can_diag.PROC/str(pid)/"environ").read_bytes().split(b"\0")
        except OSError:
            result.append({"pid": str(pid), "environment": None})
            continue
        values = {}
        for item in data:
            key, _, value = item.partition(b"=")
            name = key.decode("ascii", errors="ignore")
            if name in ENVIRONMENT_KEYS:
                values[name] = value.decode("utf-8", errors="replace")
        result.append({"pid": str(pid), "environment": values})
    return result


def align_controller_environment(*, log=lambda message: None):
    processes = process_environments()
    if len(processes) != 1 or processes[0]["environment"] is None:
        return {}
    values = processes[0]["environment"]
    # Use the same DDS discovery scope as the one local controller. Its model
    # and CAN channel are checked through ROS before any target is accepted.
    effective = {"ROS_DOMAIN_ID": values.get("ROS_DOMAIN_ID", "0"),
                 "ROS_LOCALHOST_ONLY": values.get("ROS_LOCALHOST_ONLY", "0")}
    if "RMW_IMPLEMENTATION" in values:
        effective["RMW_IMPLEMENTATION"] = values["RMW_IMPLEMENTATION"]
    changed = {key: value for key, value in effective.items() if os.getenv(key) != value}
    if "RMW_IMPLEMENTATION" not in values and "RMW_IMPLEMENTATION" in os.environ:
        os.environ.pop("RMW_IMPLEMENTATION")
        log("控制器未指定 RMW_IMPLEMENTATION，客户端改用 ROS 默认中间件。")
    if changed:
        os.environ.update(changed)
        log(f"已对齐控制器 PID {processes[0]['pid']} 的 ROS 环境："
            + "，".join(f"{key}={value}" for key, value in changed.items()))
    return changed


def log_tail(path=None):
    path = Path(path) if path is not None else Path.home()/".local/state/bayhack/controller.log"
    try:
        with path.open("rb") as file:
            file.seek(0, 2)
            size = file.tell()
            file.seek(max(0, size-32768))
            return file.read().decode("utf-8", errors="replace")
    except OSError:
        return ""


def failure_hint(path=None):
    text = log_tail(path).rsplit("=== BayHack RS 启动：", 1)[-1]
    if "No buffer space available" in text or "os error 105" in text:
        return ("控制器日志发现 SocketCAN ENOBUFS（发送队列已满），官方保护的失能请求也可能发送失败。"
                "请先按工位急停与防坠流程处理，再检查 CAN 负载、发送队列及控制器日志；不要重复启动或回零。")
    if "缺少新鲜温度反馈" in text:
        return "官方温度保护因缺少新鲜反馈停止；这不是已确认温度超标，请先核对 CAN 接收。"
    return ""


def controller_present():
    output = can_diag.command("ros2", "node", "list", "--no-daemon", "--spin-time", "2", timeout=6)
    names = [name.strip() for name in output.splitlines() if name.strip().endswith("/"+DRIVER)]
    require(len(names) <= 1, f"当前 ROS 域发现 {len(names)} 个 Seeed 控制器，请核对实例")
    require(not names or names == ["/"+DRIVER], "控制器命名空间不符，需要 /reBotArmController")
    return bool(names)


def read_controller(channel):
    try:
        with Driver(wait_for_feedback=False) as driver:
            # The node can appear before hardware initialization has created
            # its publishers. Await feedback before checking their identities.
            driver.await_feedback()
            report = driver.describe(check_actions=True)
    except ValueError as exc:
        hint = failure_hint()
        if hint and hint not in str(exc):
            raise ValueError(f"{exc}。{hint}") from exc
        raise
    require(report["channel"] == channel,
            f"已有控制器使用 {report['channel']}，界面选择了 {channel}；请修改 CAN 通道")
    return report


def connect_existing(channel, *, log=lambda message: None):
    require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
    align_controller_environment(log=log)
    require(controller_present(), f"当前 ROS_DOMAIN_ID={os.getenv('ROS_DOMAIN_ID', '42')} "
            "中没有可连接的官方控制器；请核对启动终端和桌面的 ROS 域")
    return read_controller(channel)


def connect_or_start(channel, *, log=lambda message: None):
    """An existing controller is a successful connection, including status=0."""
    require(re.fullmatch(r"can[0-9]+", channel), "CAN 通道格式应为 can2 等")
    align_controller_environment(log=log)
    if controller_present():
        return {"started": False, "status": read_controller(channel)}
    processes = list(can_diag.controller_processes())
    require(not processes,
            f"已有控制器进程（PID {', '.join(processes)}），但当前 ROS_DOMAIN_ID="
            f"{os.getenv('ROS_DOMAIN_ID', '42')} 不可见。{failure_hint() or '请核对 ROS 域、环境及启动日志。'}")
    from .rs_start import check_controller_start
    check_controller_start(channel)
    check_transport(channel)
    profile = write_profile()
    folder = Path.home()/".local/state/bayhack"
    folder.mkdir(parents=True, exist_ok=True)
    logfile = folder/"controller.log"
    slot = Path.home()/".config/bayhack/controller.lock"
    slot.parent.mkdir(parents=True, exist_ok=True)
    with logfile.open("a", encoding="utf-8") as output:
        output.write(f"\n=== BayHack RS 启动：控制 100 Hz，状态 {STATE_HZ} Hz，{channel} ===\n")
        output.flush()
        process = subprocess.Popen(
            ["flock", "--nonblock", str(slot), "ros2", "launch", "rebotarm_bringup", "bringup.launch.py",
             "model:=rs", f"channel:={channel}", f"hardware_config:={profile}", f"joint_state_rate:={STATE_HZ}.0"],
            stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    # Readiness is proved by the ROS graph and fresh feedback, not a 0.5 s sleep.
    deadline = time.monotonic()+12
    while time.monotonic() < deadline:
        if controller_present():
            return {"started": process.poll() is None, "pid": process.pid,
                    "logfile": str(logfile), "status": read_controller(channel)}
        require(process.poll() is None, f"控制器启动失败，{failure_hint()} 请查看 {logfile}")
        time.sleep(.1)
    raise ValueError(f"控制器尚未就绪，{failure_hint()} 请查看 {logfile}。已启动的进程保持运行。")


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", required=True)
    args = parser.parse_args(argv)
    try:
        report = connect_existing(args.channel, log=lambda message: print(message, file=sys.stderr))
        print("已连接现有官方控制器，不重复启动。")
        print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
        return 0
    except Exception as exc:
        print(f"连接现有控制器失败：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
