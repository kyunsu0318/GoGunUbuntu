import time
from pathlib import Path
import morai_grpc_gear_bridge as bridge

from morai.actor.actor_set_pb2 import SetTransformParam

channel = bridge.grpc.insecure_channel(
    "127.0.0.1:7789"
)

stub = bridge.ActorStub(channel)

response = stub.GetAllActorsState(
    bridge.GetAllActorsFilter(vehicle=True),
    timeout=3
)

def walk(msg):
    yield msg

    for field,value in msg.ListFields():
        if field.type != field.TYPE_MESSAGE:
            continue

        if field.label == field.LABEL_REPEATED:
            for item in value:
                yield from walk(item)
        else:
            yield from walk(value)

egos = [
    m for m in walk(response)
    if hasattr(m,"actor_info")
    and hasattr(m,"transform")
    and m.actor_info.id.value=="Ego"
]

assert len(egos)==1

ego = egos[0]

original = SetTransformParam()
original.actor_info.CopyFrom(ego.actor_info)
original.transform.CopyFrom(ego.transform)

backup = Path(
    f"logs/erp42_pose_backup_{time.time_ns()}.bin"
)

backup.write_bytes(original.SerializeToString())

print("ORIGINAL TRANSFORM:",ego.transform)
print("BACKUP:",backup)

request = SetTransformParam()
request.CopyFrom(original)

request.transform.location.x = 29.984319999772133
request.transform.location.y = 1129.0719831393108
request.transform.location.z = -0.6993517279624939
request.transform.rotation.z = 60.41420445119281

print("TARGET TRANSFORM:",request.transform)

try:
    result = stub.SetTransform(request,timeout=5)
    print("SET TRANSFORM RESPONSE:",result)
finally:
    channel.close()
