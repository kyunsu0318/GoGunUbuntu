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
            min(1.0, -steering_rad / max_steering_rad)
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


def build_morai_command(
    velocity_ms,
    acceleration_ms2,
    steering_rad,
    max_steering_rad,
    max_speed_kmh=1.0
):
    """계산 전용: 실제 차량 명령 발행 없음."""

    result = convert_control(
        velocity_ms,
        acceleration_ms2,
        steering_rad,
        max_steering_rad
    )

    # 정지 또는 감속 요청 시 보수적으로 제동
    if velocity_ms <= 0.01 or acceleration_ms2 < -0.01:
        return {
            "longl_cmd_type": 1,
            "accel": 0.0,
            "brake": 1.0,
            "velocity": 0.0,
            "front_steer": 0.0,
            "rear_steer": 0.0
        }

    # 저속 전진 명령
    if not math.isfinite(max_speed_kmh) or max_speed_kmh <= 0:
        raise ValueError("속도 제한 오류")

    return {
        "longl_cmd_type": 2,
        "accel": 0.0,
        "brake": 0.0,
        "velocity": min(
            result["velocity_kmh"],
            max_speed_kmh
        ),
        "front_steer": result["front_steer"],
        "rear_steer": 0.0
    }
