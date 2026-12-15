import math
from collections import deque


class VelocityEstimator:

    def __init__(self):
        self.history = deque(maxlen=512)

    def update(self, x, y, yaw, now, raw_speed):

        if not all(math.isfinite(v) for v in [
            x, y, yaw, now, raw_speed
        ]):
            self.history.clear()
            return None

        if raw_speed < 0:
            return None

        if self.history:

            gap = now-self.history[-1][0]

            if gap <= 0 or gap >= 0.5:
                self.history.clear()

        self.history.append((now,x,y,yaw))

        while (
            len(self.history)>1
            and now-self.history[0][0]>0.30
        ):
            self.history.popleft()

        # 인접 메시지 대신 충분한 시간 간격 확보
        candidates = [
            p for p in self.history
            if now-p[0]>=0.12
        ]

        if not candidates:
            return None

        pt,px,py,pa = min(
            candidates,
            key=lambda p:abs(now-p[0]-0.20)
        )

        dt = now-pt

        vx = (x-px)/dt
        vy = (y-py)/dt

        longitudinal = (
            vx*math.cos(yaw)+vy*math.sin(yaw)
        )

        lateral = (
            -vx*math.sin(yaw)+vy*math.cos(yaw)
        )

        heading_rate = math.atan2(
            math.sin(yaw-pa),
            math.cos(yaw-pa)
        )/dt

        estimated_speed = math.hypot(
            longitudinal,lateral
        )

        # 실제 차량이 이동 중인데 위치 미분이
        # 0을 반환하면 잘못된 정차 정보 발행 금지
        if raw_speed>0.12 and estimated_speed<0.03:
            return None

        # 원본 속도와 위치 기반 속도의
        # 심각한 불일치는 유효 데이터로 처리하지 않음
        tolerance = max(0.6,0.25*raw_speed)

        if abs(estimated_speed-raw_speed)>tolerance:
            return None

        # 원본과 추정값 모두 정차에 가까운 경우
        if raw_speed<0.02 and estimated_speed<0.02:
            longitudinal = 0.0
            lateral = 0.0

        return longitudinal,lateral,heading_rate
