"""Load the reviewed, pure geometry and state functions from ERP42 CITY30."""
import ast
import hashlib
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parent
WORKSPACE = ROOT.parent
ERP42 = WORKSPACE / "latest/hyojun/ERP42_CITY30"
LIVE = WORKSPACE / "latest/Hjb/06_GoGun_Live"
SOURCE = ERP42 / "10_destination/city30_autoware_continuous_destination.py"
SOURCE_SHA256 = "8d34005e753368e596df9f83d8dbe9bd41beae0f99dfa90fdd9f47f69c08f612"


def reviewed_checks():
    source = SOURCE.read_bytes()
    if hashlib.sha256(source).hexdigest() != SOURCE_SHA256:
        raise RuntimeError("ERP42 CITY30 source changed; review its pure functions first")
    top = ast.parse(source)
    names = {"require", "path_error", "route_state_name", "goal_matches"}
    functions = [node for node in top.body if isinstance(node, ast.FunctionDef) and node.name in names]
    if {node.name for node in functions} != names:
        raise RuntimeError("Reviewed ERP42 geometry/state symbols missing")
    destination, = [
        node.value for node in top.body if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "DESTINATION" for target in node.targets)
    ]
    namespace = {"math": math, "DESTINATION": ast.literal_eval(destination)}
    # No team-module imports, class initialization, or top-level runtime entry point.
    code = ast.Module(body=functions, type_ignores=[])
    exec(compile(code, str(SOURCE), "exec"), namespace)
    return namespace


CHECKS = reviewed_checks()
