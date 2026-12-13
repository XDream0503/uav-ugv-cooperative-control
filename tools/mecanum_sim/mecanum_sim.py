from __future__ import annotations

from dataclasses import dataclass, asdict
import json


@dataclass
class MecanumConfig:
    wheelRadius: float = 0.05
    wheelBase: float = 0.169
    wheelTrack: float = 0.21
    encoderPulsesPerRev: int = 2385
    speedSamplePeriodS: float = 0.002
    maxWheelLinearSpeed: float = 10.0


@dataclass
class ChassisSpeed:
    vx: float
    vy: float
    wz: float


@dataclass
class WheelSpeed:
    fl: float
    fr: float
    bl: float
    br: float


@dataclass
class SimulationCase:
    name: str
    input: ChassisSpeed
    wheel: WheelSpeed
    forward: ChassisSpeed


DEFAULT_CASES = [
    ("stop", ChassisSpeed(0.0, 0.0, 0.0)),
    ("forward", ChassisSpeed(0.3, 0.0, 0.0)),
    ("strafe_left", ChassisSpeed(0.0, 0.2, 0.0)),
    ("rotate_ccw", ChassisSpeed(0.0, 0.0, 1.2)),
    ("mixed", ChassisSpeed(0.25, 0.15, 0.8)),
    ("saturated", ChassisSpeed(8.0, 6.0, 20.0)),
]


def normalize_wheel_speed(speed: WheelSpeed, max_value: float) -> WheelSpeed:
    if max_value <= 0.0:
        return speed

    current_max = max(abs(speed.fl), abs(speed.fr), abs(speed.bl), abs(speed.br))
    if current_max <= max_value:
        return speed

    scale = max_value / current_max
    return WheelSpeed(
        fl=speed.fl * scale,
        fr=speed.fr * scale,
        bl=speed.bl * scale,
        br=speed.br * scale,
    )



def inverse_kinematics(config: MecanumConfig, speed: ChassisSpeed) -> WheelSpeed:
    if config.wheelRadius <= 0.0 or config.encoderPulsesPerRev <= 0 or config.speedSamplePeriodS <= 0.0:
        return WheelSpeed(0.0, 0.0, 0.0, 0.0)

    rotate_factor = 0.5 * (config.wheelBase + config.wheelTrack)
    speed_factor = (config.encoderPulsesPerRev * config.speedSamplePeriodS) / (2.0 * 3.141592653589793 * config.wheelRadius)

    wheel = WheelSpeed(
        fl=(speed.vx - speed.vy - rotate_factor * speed.wz) * speed_factor,
        fr=(speed.vx + speed.vy + rotate_factor * speed.wz) * speed_factor,
        bl=(speed.vx + speed.vy - rotate_factor * speed.wz) * speed_factor,
        br=(speed.vx - speed.vy + rotate_factor * speed.wz) * speed_factor,
    )

    if config.maxWheelLinearSpeed > 0.0:
        wheel = normalize_wheel_speed(wheel, config.maxWheelLinearSpeed * speed_factor)

    return wheel



def forward_kinematics(config: MecanumConfig, speed: WheelSpeed) -> ChassisSpeed:
    rotate_factor = 0.5 * (config.wheelBase + config.wheelTrack)
    if config.wheelRadius <= 0.0 or rotate_factor <= 0.0:
        return ChassisSpeed(0.0, 0.0, 0.0)
    if config.encoderPulsesPerRev <= 0 or config.speedSamplePeriodS <= 0.0:
        return ChassisSpeed(0.0, 0.0, 0.0)

    pulse_to_linear = (2.0 * 3.141592653589793 * config.wheelRadius) / (
        config.encoderPulsesPerRev * config.speedSamplePeriodS
    )
    speed_factor = 0.25 * pulse_to_linear

    return ChassisSpeed(
        vx=(speed.fl + speed.fr + speed.bl + speed.br) * speed_factor,
        vy=(-speed.fl + speed.fr + speed.bl - speed.br) * speed_factor,
        wz=(-speed.fl + speed.fr - speed.bl + speed.br) * speed_factor / rotate_factor,
    )



def build_default_cases(config: MecanumConfig) -> list[SimulationCase]:
    cases: list[SimulationCase] = []

    for name, chassis_speed in DEFAULT_CASES:
        wheel_speed = inverse_kinematics(config, chassis_speed)
        forward_speed = forward_kinematics(config, wheel_speed)
        cases.append(
            SimulationCase(
                name=name,
                input=chassis_speed,
                wheel=wheel_speed,
                forward=forward_speed,
            )
        )

    return cases



def simulation_to_dict(config: MecanumConfig, cases: list[SimulationCase]) -> dict:
    return {
        "config": asdict(config),
        "cases": [
            {
                "name": case.name,
                "input": asdict(case.input),
                "wheel": asdict(case.wheel),
                "forward": asdict(case.forward),
            }
            for case in cases
        ],
    }



def save_result_json(path: str, config: MecanumConfig, cases: list[SimulationCase]) -> None:
    with open(path, "w", encoding="utf-8") as fp:
        json.dump(simulation_to_dict(config, cases), fp, indent=2, ensure_ascii=False)
