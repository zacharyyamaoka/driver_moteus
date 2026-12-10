"""H3 wave 6 round 3: the repository lint behind "every moteus diagnostic stream is paced".

``unpaced_streams(source)`` names every place a file makes or hands on moteus's ``Stream`` other
than as the ``stream_class`` of driver_moteus's ``paced_stream(...)``.

WHY (W6R3.1): a guarded transport frees a board's console input only when ``paced_stream`` has
read the console's whole answer, the one proof of consumption there is. A plain ``moteus.Stream``
on a guarded transport is safe (it is refused once 128 B of its lines are unproven) but it stops
working after a few commands, on the rig. This lint makes that a test failure instead.

The names resolve as ``h3_w6r2_sender_lint`` resolves them (with its round-3 scope rules): moteus
under any name, ``from moteus import Stream as S``, ``S = moteus.Stream``, ``self._moteus.Stream``,
``from moteus import *``; and ``paced_stream`` only where it is bound to nothing but an import from
driver_moteus (or ``<driver_moteus module>.paced_stream``). Annotations and ``isinstance`` /
``issubclass`` checks are not constructions. Blind spots: those of ``h3_w6r2_sender_lint``.
"""

from __future__ import annotations

import ast

import h3_w6r2_sender_lint as sender_lint

STREAM = "Stream"
PACER = "paced_stream"
_PACER_IMPORT = sender_lint._SERVO_IMPORT + PACER


def _is_pacer(resolve: sender_lint._Resolver, node: ast.AST) -> bool:
    if isinstance(node, ast.Name):
        found = resolve.scopes.bindings_of(node.id, node)
        return node.id == PACER if found is None else all(how == _PACER_IMPORT for how in found)
    if not isinstance(node, ast.Attribute) or node.attr != PACER:
        return False
    if sender_lint._dotted(node) in resolve.scopes.attribute_rebinds:
        return False
    base = node
    while isinstance(base, ast.Attribute):
        base = base.value
    if not isinstance(base, ast.Name):
        return False
    found = resolve.scopes.bindings_of(base.id, base)
    if found is None:
        return "driver_moteus" in (sender_lint._dotted(node) or "")
    return all(how == sender_lint._SERVO_MODULE for how in found)


def _is_stream(resolve: sender_lint._Resolver, node: ast.AST) -> bool:
    if isinstance(node, ast.Name) and resolve.star and node.id == STREAM:
        found = resolve.scopes.bindings_of(node.id, node)
        if found is None or found == ["import"]:
            return True
    symbol = resolve.symbol_of(node)
    return bool(symbol) and symbol.split(".")[-1] == STREAM and symbol.startswith("moteus")


def unpaced_streams(source: str, where: str = "<source>") -> list[str]:
    tree = ast.parse(source)
    for parent in ast.walk(tree):
        for child in ast.iter_child_nodes(parent):
            child._parent = parent  # type: ignore[attr-defined]
    resolve = sender_lint._Resolver(tree)
    annotations = sender_lint._annotation_nodes(tree)
    allowed: set[int] = set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if _is_pacer(resolve, node.func):
            allowed.update(id(keyword.value) for keyword in node.keywords
                           if keyword.arg == "stream_class")
        callee = sender_lint._dotted(node.func)
        if callee in ("isinstance", "issubclass") and len(node.args) == 2:
            allowed.update(id(child) for child in ast.walk(node.args[1]))
    found: list[str] = []
    for node in ast.walk(tree):
        if id(node) in annotations or id(node) in allowed:
            continue
        if not isinstance(node, (ast.Name, ast.Attribute)):
            continue
        if not isinstance(getattr(node, "ctx", None), ast.Load):
            continue
        if isinstance(getattr(node, "_parent", None), ast.Attribute):
            continue  # the owner of a longer chain: the chain itself is judged
        if not _is_stream(resolve, node):
            continue
        parent = getattr(node, "_parent", None)
        made = isinstance(parent, ast.Call) and parent.func is node
        why = ("a moteus Stream made outside driver_moteus.paced_stream(...): its answers never "
               "free the board's console input, so the guard refuses it after 128 B"
               if made else
               "a moteus Stream handed on as a value outside paced_stream(stream_class=...): "
               "the lint cannot follow it")
        found.append(f"{where}:{node.lineno}: {ast.unparse(parent if made else node)} ({why})")
    return sorted(set(found), key=lambda line: (len(line.split(":")[0]), line))
