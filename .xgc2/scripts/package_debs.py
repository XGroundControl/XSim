#!/usr/bin/env python3
"""Assemble the CPU runtime and its source attributions from the installed files."""
import argparse
from pathlib import Path
import re
import shutil
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
PX4 = ROOT / "src/xsim/models/px4_v1_12_3/upstream"
NOTICES = (
    ROOT / "NOTICE", ROOT / "LICENSE", PX4 / "LICENSE",
    PX4 / "src/lib/ecl/LICENSE", PX4 / "src/lib/matrix/LICENSE",
    ROOT / "LICENSES/PX4-SITL-BSD.txt", ROOT / "LICENSES/nlohmann-json.txt", ROOT / "LICENSES/LICENSES-scene.txt",
    ROOT / "LICENSES/PUBLIC-DOMAIN-QuickHull.txt",
)
FILES = (
    "opt/xgc2/xsim/bin/xsim",
    "opt/xgc2/xsim/share/xsim/README.md",
    "opt/xgc2/xsim/share/xsim/config/example.json",
    "opt/xgc2/xsim/share/xsim/config/scene.json",
    "opt/xgc2/xsim/share/xsim/config/sensor-model.parameters.json",
    "opt/xgc2/xsim/share/xsim/docs/contracts/simulation-v1.md",
    "opt/xgc2/xsim/share/xsim/docs/native-sensing.md",
    "opt/xgc2/xsim/share/xsim/docs/reference.md",
    "opt/xgc2/xsim/share/xsim/fs150_native_flight_model.json",
    "opt/xgc2/xsim/share/xsim/licenses/PX4-LICENSE",
    "usr/share/xgc2/process-definitions/xsim-world.json",
)


def package(stage, output_dir, depends, version):
    if not re.fullmatch(r'[0-9][0-9a-zA-Z.+:~-]*', version):
        raise ValueError("invalid package version")
    if not depends or any(c in depends for c in "\r\n") or "sensing-" in depends:
        raise ValueError("invalid CPU package requirements")
    stage = Path(stage).resolve(strict=True)
    if (stage / 'opt/ros').exists():
        raise ValueError("unexpected ROS package in the simulator installation")
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    arch = subprocess.check_output(['dpkg', '--print-architecture'], text=True).strip()
    notices = []
    for item in NOTICES:
        if item.is_symlink() or not item.is_file() or not item.stat().st_size:
            raise ValueError(f"missing license file {item.name}")
        notices.append(item.read_text(encoding="utf-8").rstrip())
    with tempfile.TemporaryDirectory(prefix='xsim-deb-', dir=output_dir) as tmp:
        root = Path(tmp) / "xgc-sim"
        for path in FILES:
            src = stage / path
            if not src.is_file() or src.resolve() != src or not src.stat().st_size:
                raise ValueError(f"invalid or missing installation file {path}")
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, target)
            target.chmod(0o755 if path == FILES[0] else 0o644)
        doc = root / 'usr/share/doc/xgc-sim'
        doc.mkdir(parents=True)
        (doc / 'copyright').write_text('\n\n'.join(notices) + '\n')
        control = root / 'DEBIAN'
        control.mkdir()
        (control / 'control').write_text(f"""Package: xgc-sim
Version: {version}
Architecture: {arch}
Section: science
Priority: optional
Conflicts: xsim
Replaces: xsim
Maintainer: XGroundControl Maintainers <apt@xgroundcontrol.com>
Depends: {depends}
Description: Standalone ECS world and CPU observation server
""")
        for item in (root, *root.rglob("*")):
            if item.is_dir():
                item.chmod(0o755)
            elif item.parent in (control, doc):
                item.chmod(0o644)
        subprocess.run(['dpkg-deb', '--build', '--root-owner-group', str(root),
                        str(output_dir / f'xgc-sim_{version}_{arch}.deb')], check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', required=True)
    parser.add_argument('--version', required=True)
    parser.add_argument('--stage', required=True)
    parser.add_argument('--depends', required=True)
    package(**vars(parser.parse_args()))
