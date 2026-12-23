"""Start the Booster T1 23DOF C++ MuJoCo simulator (booster_mujoco).

Generates optional obstacle-course terrain XML from booster_robots/t1 and
launches simulate/build/booster_mujoco with BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE
configured for FastDDS communication (rt/low_state, rt/joint_ctrl,
rt/remote_controller_state, rt/depthimage).
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MUJOCO_ROOT = PROJECT_ROOT.parent / "booster_mujoco"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mujoco-root", type=Path, default=DEFAULT_MUJOCO_ROOT,
                        help=f"Path to booster_mujoco checkout (default: {DEFAULT_MUJOCO_ROOT})")
    parser.add_argument("--domain", "-i", type=int, default=1,
                        help="DDS domain ID (default: 1)")
    parser.add_argument("--interface", "-n", default="lo",
                        help="DDS network interface (default: lo)")
    parser.add_argument("--robot", "-r", default="t1", choices=("t1", "k1"),
                        help="Booster robot model (default: t1)")
    parser.add_argument("--scene", "-s", type=Path,
                        help="Explicit MuJoCo scene XML path (overrides --terrain)")
    parser.add_argument("--terrain", default="mixed",
                        choices=("original", "flat", "mixed", "platforms", "stones", "gaps", "stairs", "hurdles"),
                        help="Obstacle course; mixed chains platforms, stairs, and gaps sequentially (default: mixed)")
    parser.add_argument("--hand-contacts", action="store_true",
                        help="Enable ground-to-hand collision bits for SuperMimic/crawling")
    parser.add_argument("--fastdds-profile", type=Path,
                        help="Explicit FastDDS profile XML (defaults to booster_mujoco/fastdds_profile.xml)")
    args = parser.parse_args()
    if args.domain <= 0:
        parser.error("Use a positive simulation domain")

    root = args.mujoco_root.expanduser().resolve()
    binary = root / "simulate/build/booster_mujoco"
    if not binary.is_file():
        parser.error(f"Missing C++ simulator binary: {binary} (build booster_mujoco/simulate first)")

    robot_dir = root / "booster_robots" / args.robot
    default_scene = robot_dir / "scene.xml"
    if not default_scene.is_file():
        parser.error(f"Missing Booster robot scene: {default_scene}")

    profile = args.fastdds_profile
    if profile is None:
        for candidate in (root / "fastdds_profile.xml", PROJECT_ROOT / "fastdds_profile.xml"):
            if candidate.is_file():
                profile = candidate
                break

    env = os.environ.copy()
    if profile is not None and not env.get("BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE"):
        env["BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE"] = str(profile.resolve())

    temporary_scene = None
    try:
        if args.scene is not None:
            scene = args.scene.expanduser().resolve()
            if not scene.is_file():
                parser.error(f"Scene file not found: {scene}")
        elif args.terrain != "original" or args.hand_contacts:
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from terrain import generate_scene
            temporary_scene = TemporaryDirectory(prefix=f"booster-{args.robot}-terrain-")
            scene = Path(temporary_scene.name) / "scene.xml"
            sections = generate_scene(root, args.terrain, scene,
                                      robot=args.robot, hand_contacts=args.hand_contacts)
            for category, start, end, y in sections:
                print(f"Terrain {category}: x={start:.2f}..{end:.2f} m, lane center y={y:.2f} m, along +X",
                      flush=True)
        else:
            scene = default_scene

        command = [
            str(binary),
            "-i", str(args.domain),
            "-n", args.interface,
            "-r", args.robot,
            "-s", str(scene),
        ]
        print(f"Booster {args.robot.upper()} simulation: DDS domain {args.domain}, "
              f"interface {args.interface}, terrain {args.terrain}, scene {scene}", flush=True)
        if "BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE" in env:
            print(f"FastDDS profile: {env['BOOSTER_FASTRTPS_DEFAULT_PROFILES_FILE']}", flush=True)
        return subprocess.call(command, env=env)
    finally:
        if temporary_scene is not None:
            temporary_scene.cleanup()


if __name__ == "__main__":
    raise SystemExit(main())
