"""Diagnose the B601-RS PCAN-USB link and explicitly bring up a down interface."""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time

from .rs import ENABLED_CODES, operator_lock, require
from .rs_ros import DRIVER, STATUS, TOPICS, Driver

SYS = Path("/sys")
PROC = Path("/proc")
PCAN_ID = ("0c72", "000c")
BITRATE = 1_000_000
CHECK = "bash scripts/check_rs_can.sh"


@dataclass(frozen=True)
class Adapter:
    channel: str
    port: str
    usb_number: str
    ifindex: int


@dataclass(frozen=True)
class Link:
    up: bool
    lower_up: bool
    state: str
    bitrate: int | None
    rx: int
    tx: int
    rx_errors: int
    tx_errors: int
    rx_berr: int | None
    tx_berr: int | None


def read(path):
    try:
        return path.read_text().strip()
    except FileNotFoundError:
        return ""


def usb_devices():
    return {entry.name: read(entry / "devnum") for entry in (SYS / "bus/usb/devices").glob("*")
            if (read(entry / "idVendor"), read(entry / "idProduct")) == PCAN_ID}


def peak_driver():
    return SYS / "bus/usb/drivers/peak_usb"


def adapters(devices):
    found = {}
    for path in sorted(peak_driver().glob("*/net/*")):
        port = path.parent.parent.name.partition(":")[0]
        index = read(path / "ifindex")
        if port in devices and devices[port] and index.isdecimal():
            found[path.name] = Adapter(path.name, port, devices[port], int(index))
    return found


def other_usb_drivers(devices):
    usb = SYS / "bus/usb/devices"
    return sorted({driver.resolve().name for port in devices for driver in usb.glob(f"{port}:*/driver")
                   if driver.is_symlink() and driver.resolve().name != "peak_usb"})


def command(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True, timeout=5).stdout.strip()


def privileged(*args):
    print(f"[恢复] 执行 {args[0]} {' '.join(args[1:])}", flush=True)
    if os.geteuid() != 0:
        args = ("sudo", *args)
    subprocess.run(args, check=True)


def controller_processes():
    for entry in PROC.glob("[0-9]*/cmdline"):
        try:
            argv = entry.read_bytes().split(b"\0")
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if any(arg.rsplit(b"/", 1)[-1] == b"reBotArmController" for arg in argv[:3]):
            yield entry.parent.name


def require_stopped_controller():
    running = list(controller_processes())
    require(not running, f"仍检测到 Seeed 控制器进程 {'、'.join(running)}。"
            "请按工位停机流程结束控制器，再恢复 CAN 接口。")


def module_location():
    try:
        return command("modinfo", "-F", "filename", "peak_usb")
    except subprocess.CalledProcessError:
        return None


def load_peak(module):
    if module is None:
        require(module_location(), f"当前内核 {platform.release()} 找不到已安装的 peak_usb。"
                f"若此前已编译，请运行 {CHECK} --recover --module /实际路径/peak_usb.ko。")
        privileged("modprobe", "peak_usb")
        return

    module = str(module.expanduser().resolve(strict=True))
    require(command("modinfo", "-F", "name", module) == "peak_usb", "指定文件的模块名必须是 peak_usb")
    vermagic = command("modinfo", "-F", "vermagic", module).split()
    require(bool(vermagic) and vermagic[0] == platform.release(),
            f"模块 vermagic 与当前内核 {platform.release()} 不符")
    aliases = command("modinfo", "-F", "alias", module).lower().splitlines()
    require(any(alias.startswith("usb:v0c72p000c") for alias in aliases), "模块未声明支持 PCAN-USB 0c72:000c")
    privileged("modprobe", "can_dev")
    privileged("insmod", module)


def read_link(adapter):
    links = json.loads(command("ip", "-details", "-statistics", "-json", "link", "show", "dev", adapter.channel))
    require(len(links) == 1 and links[0].get("ifindex") == adapter.ifindex,
            "接口在检查期间发生变化，请重新运行脚本")
    link = links[0]
    data = link.get("linkinfo", {})
    require(data.get("info_kind") == "can", f"{adapter.channel} 的类型不是 SocketCAN")
    can = data.get("info_data", {})
    stats = link.get("stats64") or link.get("stats")
    require(stats is not None, f"无法读取 {adapter.channel} 的 CAN 收发统计")
    rx, tx = stats["rx"], stats["tx"]
    flags = link.get("flags", [])
    errors = can.get("berr_counter", {})
    return Link("UP" in flags, "LOWER_UP" in flags, can.get("state", "UNKNOWN"),
                can.get("bittiming", {}).get("bitrate"), rx["packets"], tx["packets"],
                rx["errors"], tx["errors"], errors.get("rx"), errors.get("tx"))


def replug_hint(reason):
    print(f"[下一步] {reason}。按工位流程停机后重新拔插 PCAN-USB，再运行 {CHECK} --recover。")


def healthy_link(link):
    return link.up and link.bitrate == BITRATE and link.state == "ERROR-ACTIVE"


def show_link(adapter, link):
    flags = "UP" if link.up else "DOWN"
    if link.lower_up:
        flags += ",LOWER_UP"
    print(f"[CAN] {adapter.channel} {flags}，{link.state}，速率 {link.bitrate or '未配置'} bit/s")
    if link.rx_berr is not None and link.tx_berr is not None:
        print(f"[CAN] 控制器错误计数 RX={link.rx_berr}，TX={link.tx_berr}")


def recover_link(adapter):
    with operator_lock():
        require_stopped_controller()
        require(adapters(usb_devices()).get(adapter.channel) == adapter,
                "PCAN-USB 已被拔插或接口名变化，请重新运行脚本")
        latest = read_link(adapter)
        if not latest.up:
            privileged("ip", "link", "set", "dev", adapter.channel, "up", "type", "can", "bitrate", str(BITRATE))
        return read_link(adapter)


def check_ros(channel, rx, tx):
    print(f"[ROS] ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}，"
          f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')}")
    try:
        with Driver(wait_for_feedback=False) as driver:
            driver.wait(lambda: (DRIVER, "/") in driver.node.get_node_names_and_namespaces(), 3,
                        "当前 ROS 域未发现 /reBotArmController。请核对控制器是否在运行及两个终端的 ROS 域设置")
            model, configured, namespace = driver.controller_parameters()
            print(f"[ROS] 官方控制器 model={model}，channel={configured}，arm_namespace={namespace}")
            require(model == "rs" and namespace == "rebotarm", "请按 RS 工位配置使用 model:=rs 和 arm_namespace:=rebotarm")
            require(configured == channel,
                    f"控制器使用 {configured}，实际 PCAN 接口为 {channel}。请用 channel:={channel} 更新启动配置")
            try:
                driver.await_feedback()
            except ValueError as error:
                print(f"[ROS] {error}")
                if tx > 0 and rx == 0:
                    replug_hint("采样期间 CAN 有发送但没有接收，请先核对机械臂供电、CAN 接线和终端电阻")
                else:
                    print("[下一步] 查看控制器启动终端和上述缺失 topic。CAN 历史包数无法判断当前 ROS 发布状态。")
                return False
            for topic in (STATUS, *TOPICS.values()):
                driver.single_source(topic)
            state = driver.state()
            print(f"[ROS] 七路反馈已收到，状态 {state.state}，使能 {state.enabled}，"
                  f"控制循环 {state.active}，状态码 {list(state.codes)}，错误 {list(state.errors)}")
            require(state.enabled and state.active and not state.errors and state.codes == ENABLED_CODES,
                    "RS 控制器或电机反馈状态异常，请查看官方控制器日志")
    except ImportError as error:
        print(f"[ROS] 无法导入 ROS 2 或 Seeed 消息包，{error}。请加载 Humble 和 rebotarm_ros2 工作区后重试。")
        return False
    except (ValueError, RuntimeError) as error:
        print(f"[ROS] {error}")
        return False
    if rx == 0:
        if tx > 0:
            replug_hint("ROS 已有反馈，但本次 CAN 有发送未观察到接收，请先核对机械臂供电和 CAN 接线")
        else:
            print("[CAN] 本次未观测到 RX 增量，请核对控制器是否在轮询电机后重新检查。")
        return False
    return True


def diagnose(args):
    print(f"[系统] Linux {platform.release()}", flush=True)
    devices = usb_devices()
    if not devices:
        replug_hint("系统未枚举到 PEAK PCAN-USB 0c72:000c")
        return 1
    print(f"[USB] PCAN-USB 0c72:000c，USB 路径 {'、'.join(sorted(devices))}")

    foreign = other_usb_drivers(devices)
    if foreign and not adapters(devices):
        print(f"[USB] PCAN-USB 当前绑定 {'、'.join(foreign)}。请核对 SocketCAN peak_usb 驱动配置。")
        return 1
    if not peak_driver().is_dir():
        if not args.recover:
            if location := module_location():
                print(f"[驱动] peak_usb 已安装但未注册，{location}。停机后运行 {CHECK} --recover。")
            else:
                print(f"[驱动] 当前内核没有已安装的 peak_usb。若已有匹配的编译产物，运行"
                      f" {CHECK} --recover --module /实际路径/peak_usb.ko。")
            return 1
        with operator_lock():
            require_stopped_controller()
            if not peak_driver().is_dir():
                load_peak(args.module)
        deadline = time.monotonic() + 2
        while not adapters(usb_devices()) and time.monotonic() < deadline:
            time.sleep(.1)

    devices = usb_devices()
    detected = adapters(devices)
    if not detected:
        replug_hint("peak_usb 已注册，但未找到它为 PCAN-USB 创建的网络接口")
        return 1
    print(f"[驱动] peak_usb 已绑定，实际接口 {'、'.join(detected)}")
    require(args.channel is not None or (len(devices) == 1 and len(detected) == 1),
            "检测到多个 PCAN-USB 设备或接口，请用 --channel 指定机械臂对应的一项")
    adapter = detected.get(args.channel) if args.channel else next(iter(detected.values()))
    require(adapter is not None, f"{args.channel} 当前未绑定到 PCAN-USB，实际接口 {'、'.join(detected)}")

    link = read_link(adapter)
    show_link(adapter, link)
    if not link.up:
        if not args.recover:
            print(f"[下一步] 停机后运行 {CHECK} --recover 激活接口。")
            return 1
        link = recover_link(adapter)
        show_link(adapter, link)
    if not healthy_link(link):
        print("[下一步] 先核对 1 Mbps 配置、供电、CAN-H/CAN-L 与终端电阻。"
              "已 UP 的接口保持原样，按工位停机流程处理后再恢复。")
        if link.bitrate == BITRATE and link.state in {"BUS-OFF", "ERROR-PASSIVE", "ERROR-WARNING"}:
            replug_hint(f"接口当前为 {link.state}，排除供电和总线问题后复查转接器")
        return 1
    if args.recover:
        print(f"[恢复] {adapter.channel} 已就绪。Seeed 控制器的启动参数应为 channel:={adapter.channel}。"
              f"运行 {CHECK} 检查 ROS。")
        return 0

    time.sleep(1)
    latest = read_link(adapter)
    rx, tx = latest.rx - link.rx, latest.tx - link.tx
    rx_errors, tx_errors = latest.rx_errors - link.rx_errors, latest.tx_errors - link.tx_errors
    require(min(rx, tx, rx_errors, tx_errors) >= 0, "CAN 统计在采样期间重置，请重新运行脚本")
    print(f"[CAN] 约 1 秒增量 RX +{rx}，TX +{tx}，接收错误 +{rx_errors}，发送错误 +{tx_errors}")
    berr_grew = any(before is not None and after is not None and after > before
                    for before, after in ((link.rx_berr, latest.rx_berr), (link.tx_berr, latest.tx_berr)))
    if not healthy_link(latest) or rx_errors or tx_errors or berr_grew:
        show_link(adapter, latest)
        replug_hint("采样期间 CAN 状态或错误计数异常，请先核对总线供电、接线、终端电阻和速率")
        return 1
    return 0 if check_ros(adapter.channel, rx, tx) else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recover", action="store_true", help="停机后加载 peak_usb，并激活处于 DOWN 的 PCAN-USB 接口")
    parser.add_argument("--channel", help="多只 PCAN-USB 时指定实际接口，例如 can2")
    parser.add_argument("--module", type=Path, help="--recover 时可指定针对当前内核编译的 peak_usb.ko")
    args = parser.parse_args(argv)
    if args.module is not None and not args.recover:
        parser.error("--module 只用于 --recover")
    if not sys.platform.startswith("linux"):
        parser.error("此工具须在 Jetson 的 Linux 系统运行")
    try:
        return diagnose(args)
    except (ValueError, KeyError, OSError, subprocess.SubprocessError) as error:
        detail = getattr(error, "stderr", None) or str(error)
        print(f"检查中止，{detail.strip()}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
