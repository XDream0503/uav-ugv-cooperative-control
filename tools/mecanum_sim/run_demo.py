from __future__ import annotations

import argparse
from pathlib import Path

from mecanum_sim import MecanumConfig, build_default_cases, save_result_json



def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Python 仿真: 麦克纳姆轮底盘解算")
    parser.add_argument("--out", default="tools/mecanum_sim/out", help="输出目录")
    parser.add_argument("--wheel-radius", type=float, default=0.05, help="轮半径 m")
    parser.add_argument("--wheel-base", type=float, default=0.169, help="前后轮中心距 m")
    parser.add_argument("--wheel-track", type=float, default=0.21, help="左右轮中心距 m")
    parser.add_argument("--encoder-pulses-per-rev", type=int, default=2385, help="单轮一圈编码器脉冲数")
    parser.add_argument("--speed-sample-period", type=float, default=0.002, help="速度反馈采样周期 s")
    parser.add_argument("--max-wheel-linear-speed", type=float, default=10.0, help="最大轮缘线速度 m/s")
    return parser



def main() -> None:
    args = build_parser().parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    config = MecanumConfig(
        wheelRadius=args.wheel_radius,
        wheelBase=args.wheel_base,
        wheelTrack=args.wheel_track,
        encoderPulsesPerRev=args.encoder_pulses_per_rev,
        speedSamplePeriodS=args.speed_sample_period,
        maxWheelLinearSpeed=args.max_wheel_linear_speed,
    )
    cases = build_default_cases(config)

    save_result_json(str(out_dir / "result.json"), config, cases)

    for case in cases:
        print(
            f"[OK] {case.name}: "
            f"wheel=({case.wheel.fl:.4f}, {case.wheel.fr:.4f}, {case.wheel.bl:.4f}, {case.wheel.br:.4f}) "
            f"forward=({case.forward.vx:.4f}, {case.forward.vy:.4f}, {case.forward.wz:.4f})"
        )


if __name__ == "__main__":
    main()
