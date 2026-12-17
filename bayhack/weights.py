"""Pinned GGUF pairs. Only Python's standard library and curl are needed."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

LOCK = json.loads(Path(__file__).with_name("models.lock.json").read_text("utf-8"))
PROFILES = {
    f"{size}-{q}": (record, record[q], record["vision"])
    for size, record in LOCK.items() for q in ("q4", "q8") if q in record
}
DEFAULT = "8b-q4"


def check(path, data):
    if not path.is_file() or path.stat().st_size != data["bytes"]:
        raise ValueError(f"{path} 文件缺失或长度不符，应为 {data['bytes']} 字节。")
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(4 * 1024**2), b""):
            digest.update(chunk)
    if digest.hexdigest() != data["sha256"]:
        raise ValueError(f"{path} SHA-256 不符，请移走损坏文件后重试。")
    print(f"SHA-256 OK  {path}", flush=True)


def ensure(directory, repo, data, download):
    path = directory / data["file"]
    if path.exists() or not download:
        check(path, data)
        return path
    part = path.with_suffix(".gguf.part")
    have = part.stat().st_size if part.exists() else 0
    if have < data["bytes"]:
        if shutil.disk_usage(directory).free < data["bytes"] - have + 2 * 1024**3:
            raise OSError("可用空间不足。请检查 SSD 挂载点，下载后至少预留 2 GiB。")
        url = f"https://huggingface.co/{repo['repo']}/resolve/{repo['revision']}/{path.name}"
        print(f"下载 {path.name} ({data['bytes']/1e9:.2f} GB)", flush=True)
        subprocess.run(["curl", "--fail", "--location", "--proto", "=https",
                        "--retry", "4", "--connect-timeout", "20",
                        "--speed-limit", "1024", "--speed-time", "120",
                        "--continue-at", "-", "--output", str(part), url], check=True)
    check(part, data)
    part.replace(path)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["list", "pull", "verify", "serve"])
    parser.add_argument("profile", choices=PROFILES, nargs="?", default=DEFAULT)
    parser.add_argument("--dir", type=Path, default=Path(".runtime/models"))
    parser.add_argument("--server", type=Path)
    args = parser.parse_args()
    if args.action == "list":
        for key, (repo, llm, vision) in PROFILES.items():
            size = (llm["bytes"] + vision["bytes"]) / 1e9
            print(f"{key:14} {size:5.2f} GB  {repo['repo']}")
        return
    if args.action == "serve" and (not args.server or not args.server.is_file()):
        parser.error("未找到 llama-server，请先运行 bash scripts/jetson.sh build")
    if args.action == "pull":
        args.dir.mkdir(exist_ok=True, parents=True)
    repo, *files = PROFILES[args.profile]
    model, mmproj = [ensure(args.dir, repo, f, args.action == "pull") for f in files]
    if args.action == "serve":
        port = int(os.getenv("BAYHACK_PORT", "8080"))
        if not 1 <= port <= 65535:
            raise ValueError("BAYHACK_PORT 应在 1 至 65535 之间")
        command = [
            str(args.server), "--model", str(model), "--mmproj", str(mmproj),
            "--alias", f"qwen3-vl-{args.profile}", "--host", "127.0.0.1", "--port", str(port),
            "--ctx-size", "8192", "--parallel", "1", "--gpu-layers", "all",
            "--cache-ram", "0", "--threads", "4", "--threads-batch", "4",
            "--batch-size", "512", "--ubatch-size", "256", "--jinja", "--no-webui",
        ]
        os.execv(command[0], command)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"模型准备失败，{exc}")
