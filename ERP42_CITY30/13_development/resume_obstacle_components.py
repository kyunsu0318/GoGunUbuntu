import ast
from pathlib import Path

path = Path.home()/"morai_ws/tools/restore_obstacle_components.py"

tree = ast.parse(path.read_text())

assert isinstance(tree.body[-1], ast.Try)

# 기존 복구 프로그램의 함수만 재사용
# 기존 전체 복구 절차는 다시 실행하지 않음
tree.body = tree.body[:-1]

exec(compile(tree, str(path), "exec"), globals())

from rosidl_runtime_py.set_message import set_message_fields

crop = targets[0]
occupancy = targets[1]

def saved_parameters(target):

    filename = LOGS/(
        target["node"].strip("/").replace("/","__")
        +"_recovery_params.json"
    )

    assert filename.is_file(), filename

    result = []

    for data in json.loads(filename.read_text()):

        param = ParameterMsg()

        set_message_fields(param, data)

        result.append(param)

    print("SAVED PARAMETERS:",len(result))

    return result

def endpoints(node):

    namespace,name = node.rsplit("/",1)

    inputs = n.get_subscriber_names_and_types_by_node(
        name,namespace
    )

    outputs = n.get_publisher_names_and_types_by_node(
        name,namespace
    )

    def clouds(items):

        return [
            topic for topic,types in items
            if "sensor_msgs/msg/PointCloud2" in types
        ]

    return clouds(inputs),clouds(outputs)

try:

    spin(2)

    print("===== RESUME CROPBOX RECOVERY =====")

    safe_stop()

    manager = crop["manager"]
    node = crop["node"]

    active = components(manager)

    assert node in active,(
        "CROPBOX NOT FOUND IN RECOVERY CONTAINER"
    )

    assert node_count(node)==1

    inputs,outputs = endpoints(node)

    print("CURRENT INPUTS:",inputs)
    print("CURRENT OUTPUTS:",outputs)

    assert len(inputs)==1,inputs
    assert len(outputs)==1,outputs

    crop["parameters"] = saved_parameters(crop)
    occupancy["parameters"] = saved_parameters(occupancy)

    if RAW in inputs and CROP in outputs:

        print("CROP REMAPPING ALREADY CORRECT")

    else:

        old_remaps = crop["remaps"].copy()

        crop["remaps"] = [
            "input:="+RAW,
            "output:="+CROP,
            "~/input/points:="+RAW,
            "~/output/points:="+CROP
        ]

        if inputs[0]!=RAW:
            crop["remaps"].append(
                inputs[0]+":="+RAW
            )

        if outputs[0]!=CROP:
            crop["remaps"].append(
                outputs[0]+":="+CROP
            )

        print("CORRECTED REMAPS:",crop["remaps"])

        safe_stop()

        request = UnloadNode.Request()
        request.unique_id = active[node]

        result = call(
            UnloadNode,
            manager+"/_container/unload_node",
            request
        )

        assert result.success,result.error_message

        assert wait_for(
            lambda:node_count(node)==0,10
        )

        try:

            result = load(crop,manager,False)

            assert result.success,result.error_message

        except Exception:

            if (
                node not in components(manager)
                and node_count(node)==0
            ):
                crop["remaps"] = old_remaps

                rollback = load(crop,manager,False)

                print("ROLLBACK:",rollback.success)

            raise

        assert wait_for(
            lambda:node_count(node)==1,10
        )

    def correct_connections():

        ins,outs = endpoints(node)

        return RAW in ins and CROP in outs

    assert wait_for(
        correct_connections,10
    ),("CROP REMAPPING FAILED",endpoints(node))

    print("CROP TOPIC REMAPPING: PASS")

    print("===== VERIFY CROP DATA =====")

    assert wait_data(CROP),(
        "CROP CONNECTED BUT NO DATA"
    )

    assert wait_data(GROUND),(
        "GROUND FILTER OUTPUT MISSING"
    )

    print("===== RESUME OCCUPANCY RECOVERY =====")

    if occupancy["node"] in components(ROOT):

        restore_component(occupancy)

    else:

        assert occupancy["node"] in components(
            occupancy["manager"]
        )

        print("OCCUPANCY ALREADY RESTORED")

    wait_data(GRID)
    wait_data(OBSTACLE)

    print("===== FINAL PIPELINE RESULT =====")

    topics = [
        RAW,
        CROP,
        GROUND,
        GRID,
        OBSTACLE,
        "/planning/trajectory",
        "/control/trajectory_follower/control_cmd",
        "/control/command/control_cmd"
    ]

    for topic in topics:
        subscribe(topic,raw=True)

    availability = "/system/operation_mode/availability"

    subscribe(availability)

    counts.clear()

    start = time.monotonic()
    spin(6)
    duration = time.monotonic()-start

    for topic in topics:

        print(
            f"{counts[topic]/duration:6.1f} Hz",
            topic
        )

    print(
        "AUTONOMOUS AVAILABLE:",
        getattr(
            samples.get(availability),
            "autonomous",None
        )
    )

    safe_stop()

    print("MAINTENANCE HOLD: TRUE")
    print("DRIVING AUTHORIZED: NO")
    print("RVIZ UNCHANGED")
    print("===== DONE =====")

finally:

    n.destroy_node()
    rclpy.shutdown()
