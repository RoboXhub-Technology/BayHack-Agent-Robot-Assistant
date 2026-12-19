"""Bound the RS transport load using the official hardware_config interface."""
import argparse
from contextlib import contextmanager
import copy
import json
import os
from pathlib import Path
import re
import sys

from . import can_diag
from .rs import require

CONTROL_HZ = 100
STATE_HZ = 30
MIN_TX_QUEUE = 128


def can_info(channel):
    require(isinstance(channel, str) and re.fullmatch(r"can[0-9]+", channel), "需要实际 SocketCAN 通道")
    data = json.loads(can_diag.command("ip", "-details", "-statistics", "-json", "link", "show", "dev", channel))
    require(isinstance(data, list) and len(data) == 1, f"无法读取 {channel}")
    info = data[0]
    kind = info.get("linkinfo", {})
    require(kind.get("info_kind") == "can", f"{channel} 不是 SocketCAN 接口")
    return info


def check_transport(channel):
    info = can_info(channel)
    can = info["linkinfo"]["info_data"]
    require("UP" in info.get("flags", []) and can.get("state") == "ERROR-ACTIVE"
            and can.get("bittiming", {}).get("bitrate") == can_diag.BITRATE,
            f"{channel} 未处于 1 Mbps ERROR-ACTIVE 状态，请先核对链路")
    size = info.get("txqlen", 0)
    require(type(size) is int and size >= MIN_TX_QUEUE,
            f"{channel} 发送队列仅 {size}，易出现 ENOBUFS。请先停妥机械臂并退出旧控制器，再执行 "
            f"sudo /usr/bin/python3 -m bayhack.rs_launch prepare-can --channel {channel}")
    return info


def low_load_profile(data):
    require(isinstance(data, dict) and isinstance(data.get("models"), dict), "官方 hardware_config 格式不符")
    result = copy.deepcopy(data)
    model = result["models"].get("rs")
    require(isinstance(model, dict) and isinstance(model.get("overrides"), dict), "缺少官方 RS overrides")
    model["overrides"]["rate"] = CONTROL_HZ
    return result


def write_profile(source=None, output=None):
    try:
        import yaml
    except ImportError as exc:
        raise ValueError("缺少 YAML 依赖，请安装 python3-yaml") from exc
    if source is None:
        from ament_index_python.packages import get_package_share_directory
        source = Path(get_package_share_directory("rebotarm_bringup"))/"config/rebotarm_hardware.yaml"
    data = yaml.safe_load(Path(source).read_text(encoding="utf-8"))
    profile = low_load_profile(data)
    output = Path(output) if output is not None else Path.home()/".config/bayhack/rs-desktop-hardware.json"
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix(".json.part")
    temporary.write_text(json.dumps(profile, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    temporary.replace(output)
    return output


def controller_slot():
    home = Path.home()
    if os.name == "posix" and os.geteuid() == 0 and os.getenv("SUDO_USER"):
        import pwd
        home = Path(pwd.getpwnam(os.environ["SUDO_USER"]).pw_dir)
    return home/".config/bayhack/controller.lock"


@contextmanager
def stopped_slot():
    # Do not create a root-owned file in the desktop user's configuration.
    slot = controller_slot()
    if not slot.exists():
        yield
        return
    import fcntl
    with slot.open("r") as file:
        try:
            fcntl.flock(file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError("控制器启动器仍在运行；请按工位停机流程退出后再配置 CAN") from exc
        yield


def prepare_can(channel):
    require(sys.platform == "linux", "CAN 配置仅用于 Jetson/Linux")
    require(os.geteuid() == 0, "请使用 sudo /usr/bin/python3 -m bayhack.rs_launch prepare-can --channel can2")
    with stopped_slot():
        require(not list(can_diag.controller_processes()), "仍有 Seeed 控制器进程，未修改 CAN")
        info = can_info(channel)
        size = info.get("txqlen", 0)
        require(type(size) is int and size >= 0, "无法读取 CAN 发送队列长度，未修改接口")
        if size < MIN_TX_QUEUE:
            can_diag.command("ip", "link", "set", "dev", channel, "txqueuelen", str(MIN_TX_QUEUE))
        latest = can_info(channel)
        require(latest.get("ifindex") == info.get("ifindex"), "CAN 接口在配置期间发生变化，请重新检查")
        require(latest["linkinfo"]["info_data"].get("bittiming") ==
                info["linkinfo"]["info_data"].get("bittiming"), "CAN 位时序在配置期间发生变化，请重新检查")
        require(type(latest.get("txqlen")) is int and latest["txqlen"] >= MIN_TX_QUEUE,
                "CAN 发送队列长度未生效，请核对接口配置")
        return {"channel": channel, "txqueuelen": latest["txqlen"],
                "bitrate_unchanged": True, "movement_requested": False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for name in ("profile", "prepare-can"):
        command = sub.add_parser(name)
        command.add_argument("--channel", required=True)
    args = parser.parse_args(argv)
    try:
        if args.command == "profile":
            check_transport(args.channel)
            print(write_profile())
        else:
            print(json.dumps(prepare_can(args.channel), ensure_ascii=False, indent=2))
        return 0
    except Exception as exc:
        print(f"启动准备失败：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
