"""main.py imports everything twice: once in a ``try`` and once in the
``except ModuleNotFoundError`` branch that the robot actually runs. A name
added to the first branch only passes every test on a development machine and
crashes the service on the robot at its first use (2026-12-17 21:55:
``NameError: name 'CorridorQuality' is not defined``, three restarts until
the fix). Both branches must bind the same names."""
import ast
from pathlib import Path

MAIN = Path(__file__).resolve().parents[1] / "app" / "main.py"


def _bound_names(nodes):
    names = set()
    for node in ast.walk(ast.Module(body=list(nodes), type_ignores=[])):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            for alias in node.names:
                names.add((alias.asname or alias.name).split(".")[0])
    return names


def test_both_import_branches_bind_the_same_names():
    tree = ast.parse(MAIN.read_text())
    found = False
    for node in tree.body:
        if not isinstance(node, ast.Try):
            continue
        for handler in node.handlers:
            exc = handler.type
            if isinstance(exc, ast.Name) and exc.id == "ModuleNotFoundError":
                found = True
                first = _bound_names(node.body)
                second = _bound_names(handler.body)
                missing = sorted(first - second)
                assert not missing, (
                    "imported in the try branch only (the robot runs the "
                    "except branch): %s" % ", ".join(missing))
    assert found, "main.py no longer has the try / except ModuleNotFoundError import block"
