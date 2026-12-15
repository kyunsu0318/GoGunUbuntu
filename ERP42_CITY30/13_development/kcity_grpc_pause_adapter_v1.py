#!/usr/bin/env python3
import sys
import re
import grpc
import importlib
from pathlib import Path

ROOT = (
    Path.home()
    / "morai_ws/morai_grpc_official"
    / "scripts/lib/grpc/src/proto"
)


class PauseAdapter:
    def __init__(self):
        sys.path.insert(0, str(ROOT))

        importlib.import_module(
            "morai.common.enum_pb2"
        )
        importlib.import_module(
            "morai.simulation.simulation_enum_pb2"
        )

        self.module = importlib.import_module(
            "morai.simulation.simulation_pb2_grpc"
        )

        source = Path(
            self.module.__file__
        ).read_text()

        pattern = (
            r"self\.Pause\s*=\s*channel\.unary_unary"
            r"\([\s\S]*?request_serializer\s*=\s*"
            r"(\w+)\.(\w+)\.SerializeToString"
        )

        match = re.search(pattern, source)

        if match is None:
            raise RuntimeError(
                "Pause 요청 타입 확인 실패"
            )

        alias, cls_name = match.groups()
        proto_module = getattr(self.module, alias)
        request_cls = getattr(proto_module, cls_name)

        self.request = request_cls()
        self.channel = None
        self.stub = None

    def connect(self):
        self.channel = grpc.insecure_channel(
            "127.0.0.1:7789"
        )

        grpc.channel_ready_future(
            self.channel
        ).result(timeout=3)

        self.stub = self.module.SimulationStub(
            self.channel
        )

        return callable(self.stub.Pause)

    def close(self):
        if self.channel is not None:
            self.channel.close()


def main():
    print("===== K-CITY PAUSE ADAPTER V1 =====")
    print("MODE: PROBE ONLY")

    adapter = None

    try:
        adapter = PauseAdapter()

        print(
            "PAUSE_REQUEST_TYPE:",
            type(adapter.request).__name__
        )

        serialized = (
            adapter.request.SerializeToString()
        )

        print(
            "REQUEST_SERIALIZATION:",
            "PASS" if isinstance(
                serialized, bytes
            ) else "FAIL"
        )

        ready = adapter.connect()

        print(
            "GRPC_CONNECTION:",
            "PASS" if ready else "CHECK_REQUIRED"
        )

        print("PAUSE_CLIENT_READY:", ready)
        print("PAUSE_CALLED: NO")
        print("RESUME_CALLED: NO")
        print("CTRL_OUTPUT: OFF")
        print(
            "ADAPTER_PROBE:",
            "PASS" if ready else "CHECK_REQUIRED"
        )

    except Exception as exc:
        print("ADAPTER_PROBE: CHECK_REQUIRED")
        print("ERROR:", type(exc).__name__)
        print("DETAIL:", str(exc)[:500])

    finally:
        if adapter is not None:
            adapter.close()


if __name__ == "__main__":
    main()
