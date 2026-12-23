"""Connect a trusted local SONIC installation to T1. Never copy training checkpoints."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RUNTIME = ROOT / "runtime"
WEIGHTS = ROOT / "checkpoints/T1_l3/add56"
CLIP = "squat_001__A359"
REVISION = "1e1ec4f5f27e6c3e03048f693bd7c60cce04afda"


def require_file(path):
    if not path.is_file():
        raise SystemExit(f"缺少文件 {path}")
    with path.open("rb") as stream:
        if stream.read(50).startswith(b"version https://git-lfs.github.com"):
            raise SystemExit(f"请先用 git lfs pull 获取实际文件 {path}")


def digest(path):
    require_file(path)
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def verify(path, expected):
    if digest(path) != expected:
        raise SystemExit(f"SHA-256 不匹配，请核实版本 {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--local", type=Path, help="已可运行的 T1 遥操作根目录")
    group.add_argument("--upstream", type=Path, help=f"已构建的 GR00T-WholeBodyControl {REVISION}")
    parser.add_argument("--weights", type=Path, help="包含 T1 编码器与解码器 ONNX 的目录")
    parser.add_argument("--planner", type=Path, help="指定 planner_sonic.onnx")
    parser.add_argument("--python", type=Path, help="含 Pico SDK 的 Python 解释器")
    args = parser.parse_args()
    if args.local:
        local = args.local.expanduser().resolve()
        base = local / "src/sonic_add56"
        upstream = base / "official"
        weights = local / "checkpoints/T1_l3/add56"
        clip = base / "reference" / CLIP
        python = Path("/usr/bin/python3")
    else:
        upstream = args.upstream.expanduser().resolve()
        weights = WEIGHTS
        clip = upstream / "gear_sonic_deploy/reference/example" / CLIP
        python = upstream / ".venv_teleop/bin/python"
    deploy = upstream / "gear_sonic_deploy"
    python = (args.python or python).expanduser().absolute()
    weights = (args.weights or weights).expanduser().resolve()
    planner = (args.planner or deploy / "planner/target_vel/V2/planner_sonic.onnx").expanduser().resolve()
    controller = deploy / "target/release/g1_deploy_onnx_ref"
    for executable in [python, controller]:
        require_file(executable)
        if not os.access(executable, os.X_OK):
            raise SystemExit(f"没有执行权限 {executable}")
    for name in ["scripts/pico_manager_thread_server.py", "scripts/run_sim_loop.py",
                 "data/human/human_joints_info.pkl", "data/robot_model/model_data/g1/g1_29dof_with_hand.urdf"]:
        require_file(upstream / "gear_sonic" / name)
    for filename in ["body_ang_vel", "body_lin_vel", "body_pos", "body_quat", "joint_pos", "joint_vel"]:
        require_file(clip / (filename + ".csv"))
    copies = []
    for manifest in [WEIGHTS / "weights.sha256", ROOT / "runtime.sha256"]:
        for line in manifest.read_text().splitlines():
            sha, name = line.split()
            dest = manifest.parent / name
            src = dest
            if dest.suffix == ".onnx":
                src = planner if dest.name == "planner_sonic.onnx" else weights / dest.name
                if dest.exists() or dest.is_symlink():
                    if dest.is_symlink():
                        raise SystemExit(f"拒绝通过软链接写入 {dest}")
                    verify(dest, sha)
                else:
                    copies.append((src, dest, sha))
            verify(src, sha)

    links = {"official": upstream, "python": python, "reference/" + CLIP: clip}
    if args.local:
        if not (base / "deps").is_dir():
            raise SystemExit("缺少本地 deps 目录")
        links["deps"] = base / "deps"
    RUNTIME.mkdir(exist_ok=True)
    if not args.local and (RUNTIME / "deps").is_symlink():
        raise SystemExit("切换环境前请将 runtime 目录移走后重新配置")
    for name, target in links.items():
        path = RUNTIME / name
        if path.is_symlink() and path.readlink() == target:
            continue
        if path.exists() or path.is_symlink():
            raise SystemExit(f"不会覆盖 {path}，请先移走 runtime 目录")
    for src, dest, sha in copies:
        dest.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=dest.parent) as work:
            tmp = Path(work) / dest.name
            shutil.copyfile(src, tmp)
            verify(tmp, sha)
            os.link(tmp, dest)
    for name, target in links.items():
        path = RUNTIME / name
        path.parent.mkdir(exist_ok=True)
        if not path.is_symlink():
            path.symlink_to(target)
    print("已连接外部 SONIC 环境，三个 ONNX 文件校验通过。请执行 ./启动_T1_PICO.sh --check")


if __name__ == "__main__":
    main()
