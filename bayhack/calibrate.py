"""Run offline B601 calibration or preview fingertip tracking on a camera."""
import argparse
from contextlib import ExitStack
from pathlib import Path
import sys

import cv2

from .calibration_plan import EXAMPLE
from .calibration_session import Session
from .orbbec import add_orbbec_selection


def check(session):
    """Run the same pipeline as the GUI with two initial synthetic clicks."""
    session.select(session.frame.centers)
    session.start()
    while session.state == "running":
        session.step()
    print(f"{session.message}，已保存 {len(session.samples)} / {len(session.plan)} 个虚拟点位")
    if session.folder:
        print(session.folder.resolve())
    if session.report:
        metrics = session.report["validation"]
        print(f"合成数据独立验证 P95 {metrics['p95_mm']:.2f} mm，最大 {metrics['max_mm']:.2f} mm")
    return 0 if session.state == "passed" else 3


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python3 -m bayhack.calibrate", description="B601-RS 自动标定与双指尖跟踪，不控制真机",
                                     allow_abbrev=False)
    parser.add_argument("--plan", type=Path, help="虚拟示教器导出的 JSON，默认加载 24 点示例")
    parser.add_argument("--fit-count", type=int, help="前 N 个用于拟合，其余独立验证，默认 18")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="无界面跑一轮虚拟标定，自动选中合成图的两个纹理中心")
    mode.add_argument("--camera", action="store_true", help="仅打开 Orbbec 彩深预览，测试指尖跟踪，不采集标定数据")
    mode.add_argument("--replay", type=Path, help="本地同步 RGB-D 和实测位姿录制清单")
    add_orbbec_selection(parser.add_mutually_exclusive_group())
    args = parser.parse_args(argv)
    if not args.camera and (args.orbbec_ip is not None or args.orbbec_serial is not None):
        parser.error("仅 --camera 可指定相机")
    if args.camera and (args.plan is not None or args.fit_count is not None):
        parser.error("只读相机预览不使用点位或拟合参数")
    if args.replay and not args.plan:
        parser.error("录制回放需要 --plan 指定对应的点位顺序")
    if args.fit_count is None:
        args.fit_count = 18
    args.plan = args.plan or EXAMPLE
    try:
        if args.check:
            return check(Session(args.plan, args.fit_count))
        from .calibration_ui import show
        with ExitStack() as stack:
            if args.camera:
                from .calibration_live import LiveMonitor
                session = stack.enter_context(LiveMonitor(ip=args.orbbec_ip, serial=args.orbbec_serial))
            else:
                session = Session(args.plan, args.fit_count, args.replay)
            return show(session, args)
    except KeyboardInterrupt:
        # Also cover startup and --check, before the GUI installs its handlers.
        print("标定已中断，已写入的完整样本保留。", file=sys.stderr)
        return 130
    except ImportError as error:
        print(f"缺少依赖 {error}，图形模式请安装 python3-tk 和相应相机依赖。", file=sys.stderr)
    except (OSError, ValueError, RuntimeError, cv2.error) as error:
        print(f"无法继续标定，{error}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
