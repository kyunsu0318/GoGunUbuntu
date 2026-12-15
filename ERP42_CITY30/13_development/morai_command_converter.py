import math

def convert_control(
    velocity_ms,
    acceleration_ms2,
    steering_rad,
    max_steering_rad=None
):
    values = [
        velocity_ms,
        acceleration_ms2,
        steering_rad
    ]

    if not all(math.isfinite(v) for v in values):
        raise ValueError("비정상 제어 수치")

    if velocity_ms < 0:
        raise ValueError("후진 명령 미지원")

    if max_steering_rad is None:
        raise ValueError(
            "ERP42 최대 조향각 미확인: 변환 차단"
        )

    if (
        not math.isfinite(max_steering_rad)
        or max_steering_rad <= 0
    ):
        raise ValueError("최대 조향각 오류")

    if abs(steering_rad) > max_steering_rad:
        raise ValueError("최대 조향각 초과: 변환 차단")

    return {
        "velocity_kmh": velocity_ms * 3.6,
        "acceleration_ms2": acceleration_ms2,
        "front_steer": max(
            -1.0,
            min(1.0, steering_rad / max_steering_rad)
        )
    }


if __name__ == "__main__":
    print("===== V4 변환 모듈 안전 검사 =====")

    try:
        convert_control(1.0, 0.0, 0.1)
    except ValueError as exc:
        print("예상된 변환 차단:", exc)

    print("실제 MORAI 명령 발행: 없음")
    print("===== 확인 완료 =====")
