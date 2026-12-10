"""H3 wave 6 round 2: the repository lint behind "every moteus transport is opened guarded".

``unguarded_senders(source)`` names every place a file makes a moteus transport other than as the
argument of driver_moteus's ``guard_transport(...)`` (``open_fdcanusb`` is that), and every moteus
``Controller`` it makes without a transport (moteus then opens its default one, unguarded),
however the names are spelled:

- the moteus module under any name: ``import moteus as m``, ``import moteus.fdcanusb as fd``,
  ``from moteus import fdcanusb``, ``m = importlib.import_module("moteus")`` /
  ``__import__("moteus")``, driver_moteus's ``_load_moteus()``, and (as wave 6 did) any name or
  attribute chain whose text says "moteus" (``self._moteus``, a ``moteus`` parameter);
- its constructors under any name: ``from moteus import Fdcanusb as Adapter``,
  ``from moteus.fdcanusb import Fdcanusb``, ``from moteus import *``, a constructor assigned to a
  name or attribute (``Adapter = m.Fdcanusb``; ``self.factory = moteus.PythonCan``), and
  ``getattr(m, "Fdcanusb")`` with a literal name;
- the names moteus alone uses (``Fdcanusb``, ``FdcanusbDevice``, ``PythonCan``,
  ``PythonCanDevice``, ``TransportWrapper``, ``get_singleton_transport``, ``Pi3Hat*``) on any
  owner at all, so a module handed in under another name is caught too;
- a constructor handed on as a value instead of called (``partial(moteus.Fdcanusb, ...)``, a
  factory argument, a list of them): the lint cannot follow it, so it is named;
- ``Controller(...)`` from moteus under any name, or a class in the same file derived from it,
  without a ``transport`` (keyword, or the 8th positional), with ``transport=None``, or with only
  ``**kwargs`` that may or may not carry one;
- a ``guard_transport`` defined in the file itself (it would shadow the shared one).

[H3 wave 6 round 3, W6R3.2] A guard is trusted only where its name resolves, by Python's own
scoping (function, lambda and comprehension scopes; ``global`` and ``nonlocal``; class bodies not
enclosing), to nothing but an import of driver_moteus's guard (or to no binding at all, which
cannot run): a parameter, a local assignment or lambda, a rebinding of the imported alias, a
later import from elsewhere, a ``for`` / ``with`` / ``except`` target, or an assignment to
``<module>.guard_transport`` voids it. An attribute guard (``driver_moteus.guard_transport``) needs
its owner to resolve the same way to an import of driver_moteus. And ``Controller``'s transport
is inspected wherever it is passed, keyword or 8th positional: ``None``, a name bound only to
``None`` in its scope, or a ``*`` / ``**`` spread the lint cannot see through, is unguarded.

Blind spots, stated: a moteus module or constructor reached through a computed name
(``getattr(m, name)``, ``importlib.import_module(name)``, ``exec``/``eval``, ``globals()[...]``),
a module object handed in under a name that does not say "moteus" whose generic constructor
(``Transport``, ``Controller``) is then called, a guard replaced from another module at run time
(``setattr``, or monkeypatching driver_moteus from a file the scan skips), a transport expression
that is ``None`` only at run time (a call that returns it), and a transport made in another
process (moteus_tool; H3.md "Wave 6 round 2 results", W6R2.6). Annotations are not constructions
and are skipped.
"""

from __future__ import annotations

import ast

MOTEUS = "moteus"
# moteus 1.0.0's transport makers (moteus/export.py ALL; transport_factory.py) and pi3hat's.
TRANSPORT_MAKERS = frozenset({
    "Fdcanusb", "FdcanusbDevice", "PythonCan", "PythonCanDevice", "Transport", "TransportWrapper",
    "get_singleton_transport", "TRANSPORT_FACTORIES", "FdcanusbFactory", "PythonCanFactory",
    "Pi3HatRouter", "Pi3HatDevice", "Pi3HatChildDevice",
})
# Names nothing but moteus (or pi3hat) uses: caught on any owner.
DISTINCTIVE = frozenset(TRANSPORT_MAKERS - {"Transport"})
CONTROLLER = "Controller"
CONTROLLER_TRANSPORT_POSITION = 7  # Controller(id, 6 resolutions, transport, ...)
GUARDS = frozenset({"guard_transport", "open_fdcanusb"})
GUARD_HOMES = ("driver_moteus", "frame_budget")  # where a real guard is imported from


def _dotted(node: ast.AST) -> str | None:
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        owner = _dotted(node.value)
        return None if owner is None else f"{owner}.{node.attr}"
    return None


# [H3 wave 6 round 3] W6R3.2: name bindings by scope. WHY: round 2 trusted any name spelled like an
# imported guard, so a parameter, a local lambda or a rebound alias named guard_transport passed
# an unguarded transport (Codex); these kinds say what each binding is.
_SERVO_IMPORT = "driver_moteus import of "  # from driver_moteus[.frame_budget] import <name>
_GUARD_IMPORTS = frozenset(_SERVO_IMPORT + guard for guard in GUARDS)
_SERVO_MODULE = "driver_moteus module"  # import driver_moteus / from driver_moteus import frame_budget
_NONE = "None"  # an assignment of the constant None


class _Scope:
    def __init__(self, node: ast.AST, parent: _Scope | None, kind: str):
        self.node = node
        self.parent = parent
        self.kind = kind  # "module" | "function" | "class"
        self.bindings: dict[str, list[str]] = {}
        self.declared_global: set[str] = set()
        self.declared_nonlocal: set[str] = set()

    def bind(self, name: str, how: str) -> None:
        self.bindings.setdefault(name, []).append(how)


def _is_servo_home(module: str, level: int) -> bool:
    head = module.split(".")[0] if module else ""
    return head == "driver_moteus" or (level > 0 and module in ("frame_budget", ""))


class _Scopes:
    """Every name binding in one file, by scope, as Python resolves names (W6R3.2).

    WHY by scope: round 2 trusted any name spelled like an imported guard, so a parameter, a local
    lambda or a rebound alias named ``guard_transport`` passed an unguarded transport (Codex)."""

    def __init__(self, tree: ast.Module):
        self.module = _Scope(tree, None, "module")
        self.scope_of: dict[int, _Scope] = {}  # id(Name / Attribute node) -> the scope it is in
        self.attribute_rebinds: set[str] = set()  # "owner.attr" assigned anywhere in the file
        self._visit_body(tree.body, self.module)

    # binding sites -----------------------------------------------------------------------------
    def _owner(self, scope: _Scope, name: str) -> _Scope:
        if name in scope.declared_global:
            return self.module
        if name in scope.declared_nonlocal:
            outer = scope.parent
            while outer is not None and (outer.kind == "class" or name not in outer.bindings):
                if outer.kind == "module":
                    break
                outer = outer.parent
            return outer if outer is not None else self.module
        return scope

    def _bind_target(self, target: ast.AST, scope: _Scope, how: str) -> None:
        if isinstance(target, ast.Name):
            self._owner(scope, target.id).bind(target.id, how)
        elif isinstance(target, (ast.Tuple, ast.List)):
            for element in target.elts:
                self._bind_target(element, scope, how)
        elif isinstance(target, ast.Starred):
            self._bind_target(target.value, scope, how)
        elif isinstance(target, ast.Attribute):
            dotted = _dotted(target)
            if dotted is not None:
                self.attribute_rebinds.add(dotted)
            self._visit(target, scope)
        else:
            self._visit(target, scope)

    def _declarations(self, body: list[ast.stmt], scope: _Scope) -> None:
        """``global`` / ``nonlocal`` apply to the whole function body, wherever they appear."""

        stack = list(body)
        while stack:
            node = stack.pop()
            if isinstance(node, ast.Global):
                scope.declared_global.update(node.names)
            elif isinstance(node, ast.Nonlocal):
                scope.declared_nonlocal.update(node.names)
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef, ast.Lambda)):
                continue
            stack.extend(ast.iter_child_nodes(node))

    def _visit_body(self, body: list[ast.stmt], scope: _Scope) -> None:
        if scope.kind != "class":
            self._declarations(body, scope)
        for statement in body:
            self._visit(statement, scope)

    def _function(self, node: ast.AST, scope: _Scope) -> None:
        inner = _Scope(node, scope, "function")
        arguments = node.args
        for argument in (*arguments.posonlyargs, *arguments.args, *arguments.kwonlyargs,
                         arguments.vararg, arguments.kwarg):
            if argument is not None:
                inner.bind(argument.arg, "parameter")
        for default in (*arguments.defaults, *[d for d in arguments.kw_defaults if d]):
            self._visit(default, scope)
        if isinstance(node, ast.Lambda):
            self._declarations([], inner)
            self._visit(node.body, inner)
        else:
            for decorator in node.decorator_list:
                self._visit(decorator, scope)
            self._visit_body(node.body, inner)

    def _visit(self, node: ast.AST, scope: _Scope) -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            self._owner(scope, node.name).bind(node.name, "def")
            self._function(node, scope)
            return
        if isinstance(node, ast.Lambda):
            self._function(node, scope)
            return
        if isinstance(node, ast.ClassDef):
            self._owner(scope, node.name).bind(node.name, "class")
            for child in (*node.bases, *node.keywords, *node.decorator_list):
                self._visit(child, scope)
            self._visit_body(node.body, _Scope(node, scope, "class"))
            return
        if isinstance(node, (ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
            inner = _Scope(node, scope, "function")
            for index, generator in enumerate(node.generators):
                self._visit(generator.iter, scope if index == 0 else inner)
                self._bind_target(generator.target, inner, "comprehension")
                for condition in generator.ifs:
                    self._visit(condition, inner)
            for part in ((node.key, node.value) if isinstance(node, ast.DictComp)
                         else (node.elt,)):
                self._visit(part, inner)
            return
        if isinstance(node, ast.Import):
            for alias in node.names:
                local = alias.asname or alias.name.split(".")[0]
                servo = alias.name.split(".")[0] == "driver_moteus"
                self._owner(scope, local).bind(local, _SERVO_MODULE if servo else "import")
            return
        if isinstance(node, ast.ImportFrom):
            home = _is_servo_home(node.module or "", node.level)
            for alias in node.names:
                if alias.name == "*":
                    scope.bind("*", "import")
                    continue
                local = alias.asname or alias.name
                if home and alias.name == "frame_budget":
                    how = _SERVO_MODULE
                elif home:
                    how = _SERVO_IMPORT + alias.name
                else:
                    how = "import"
                self._owner(scope, local).bind(local, how)
            return
        if isinstance(node, ast.Assign):
            how = (_NONE if isinstance(node.value, ast.Constant) and node.value.value is None
                   else "assignment")
            for target in node.targets:
                self._bind_target(target, scope, how)
            self._visit(node.value, scope)
            return
        if isinstance(node, (ast.AnnAssign, ast.AugAssign)):
            value = getattr(node, "value", None)
            how = (_NONE if isinstance(node, ast.AnnAssign) and isinstance(value, ast.Constant)
                   and value.value is None else "assignment")
            self._bind_target(node.target, scope, how)
            if value is not None:
                self._visit(value, scope)
            return
        if isinstance(node, ast.NamedExpr):
            owner = scope
            while owner.kind == "function" and isinstance(owner.node, (
                    ast.ListComp, ast.SetComp, ast.GeneratorExp, ast.DictComp)):
                owner = owner.parent
            self._bind_target(node.target, owner, "assignment")
            self._visit(node.value, scope)
            return
        if isinstance(node, (ast.For, ast.AsyncFor)):
            self._bind_target(node.target, scope, "loop target")
            for child in (node.iter, *node.body, *node.orelse):
                self._visit(child, scope)
            return
        if isinstance(node, (ast.With, ast.AsyncWith)):
            for item in node.items:
                self._visit(item.context_expr, scope)
                if item.optional_vars is not None:
                    self._bind_target(item.optional_vars, scope, "with target")
            for child in node.body:
                self._visit(child, scope)
            return
        if isinstance(node, ast.ExceptHandler):
            if node.name:
                self._owner(scope, node.name).bind(node.name, "except target")
            for child in (*([node.type] if node.type else []), *node.body):
                self._visit(child, scope)
            return
        if isinstance(node, ast.Delete):
            for target in node.targets:
                self._bind_target(target, scope, "deletion")
            return
        if isinstance(node, (ast.MatchAs, ast.MatchStar)) and node.name:
            self._owner(scope, node.name).bind(node.name, "match target")
        if isinstance(node, ast.MatchMapping) and node.rest:
            self._owner(scope, node.rest).bind(node.rest, "match target")
        if isinstance(node, (ast.Name, ast.Attribute)):
            self.scope_of[id(node)] = scope
        for child in ast.iter_child_nodes(node):
            self._visit(child, scope)

    # resolution --------------------------------------------------------------------------------
    def bindings_of(self, name: str, node: ast.AST) -> list[str] | None:
        """How ``name``, read at ``node``, may be bound: the binding kinds of the scope Python
        looks it up in, or None when nothing in the file binds it."""

        scope = self.scope_of.get(id(node), self.module)
        if name in scope.declared_global:
            return self.module.bindings.get(name) or self.module.bindings.get("*")
        first = True
        while scope is not None:
            if scope.kind != "class" or first:
                if name in scope.bindings:
                    return scope.bindings[name]
                if "*" in scope.bindings:
                    return ["import"]  # a star import may bind it to anything
            first = False
            scope = scope.parent
        return None


class _Resolver:
    """What each name in one file refers to, as far as a static reading can tell."""

    def __init__(self, tree: ast.Module):
        self.scopes = _Scopes(tree)  # [H3 wave 6 round 3] W6R3.2
        self.modules: dict[str, str] = {}  # local name -> "moteus" or "moteus.<submodule>"
        self.symbols: dict[str, str] = {}  # local name -> "moteus...<Name>"
        self.guards: set[str] = set()
        self.star = False
        self.local_guard_defined = False
        self.controller_classes: set[str] = set()
        self._collect(tree)

    def _collect(self, tree: ast.Module) -> None:
        nodes = list(ast.walk(tree))
        for node in nodes:
            if isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == MOTEUS or alias.name.startswith(MOTEUS + "."):
                        if alias.asname:
                            self.modules[alias.asname] = alias.name
                        else:
                            self.modules[MOTEUS] = MOTEUS
                    if alias.name.split(".")[0] in GUARD_HOMES or any(
                            home in alias.name for home in GUARD_HOMES):
                        self.modules.setdefault(alias.asname or alias.name.split(".")[0],
                                                "driver_moteus")
            elif isinstance(node, ast.ImportFrom):
                module = node.module or ""
                if module == MOTEUS or module.startswith(MOTEUS + "."):
                    for alias in node.names:
                        if alias.name == "*":
                            self.star = True
                            continue
                        local = alias.asname or alias.name
                        if alias.name[:1].islower() and alias.name not in TRANSPORT_MAKERS:
                            self.modules[local] = f"{module}.{alias.name}"  # a submodule
                        else:
                            self.symbols[local] = f"{module}.{alias.name}"
                elif any(home in module for home in GUARD_HOMES) or (node.level and module in (
                        "frame_budget", "")):
                    for alias in node.names:
                        if alias.name in GUARDS:
                            self.guards.add(alias.asname or alias.name)
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                if node.name == "guard_transport":
                    self.local_guard_defined = True
        # assignments, to a fixed point: m = importlib.import_module("moteus"); A = m.Fdcanusb
        for _ in range(4):
            for node in nodes:
                if isinstance(node, (ast.Assign, ast.AnnAssign)) and node.value is not None:
                    targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                    module = self.module_of(node.value)
                    symbol = self.symbol_of(node.value)
                    for target in targets:
                        name = _dotted(target)
                        if name is None:
                            continue
                        if module:
                            self.modules[name] = module
                        elif symbol:
                            self.symbols[name] = symbol
                elif isinstance(node, ast.ClassDef):
                    if any(self.is_controller(base) for base in node.bases):
                        self.controller_classes.add(node.name)

    # what an expression is --------------------------------------------------------------------
    def module_of(self, node: ast.AST) -> str | None:
        if isinstance(node, ast.IfExp):  # x = import_module("moteus") if m is None else m
            return self.module_of(node.body) or self.module_of(node.orelse)
        if isinstance(node, ast.Call):
            callee = _dotted(node.func) or ""
            literal = (node.args[0].value if node.args and isinstance(node.args[0], ast.Constant)
                       else None)
            if callee.split(".")[-1] in ("import_module", "__import__") and isinstance(
                    literal, str) and (literal == MOTEUS or literal.startswith(MOTEUS + ".")):
                return literal
            if callee.split(".")[-1] == "_load_moteus":
                return MOTEUS
            return None
        name = _dotted(node)
        if name is None:
            return None
        if name in self.modules:
            return self.modules[name]
        head, _, rest = name.partition(".")
        if head in self.modules and rest and rest[:1].islower() and rest.split(".")[-1] not in \
                TRANSPORT_MAKERS:
            return f"{self.modules[head]}.{rest}"
        return None

    def symbol_of(self, node: ast.AST) -> str | None:
        """The moteus symbol ``node`` names (``moteus.fdcanusb.Fdcanusb``...), or None."""

        if isinstance(node, ast.Call) and _dotted(node.func) == "getattr" and len(node.args) >= 2 \
                and isinstance(node.args[1], ast.Constant) and isinstance(node.args[1].value, str):
            owner = node.args[0]
            if self.module_of(owner) or self._says_moteus(owner):
                return f"{MOTEUS}.{node.args[1].value}"
            return None
        if isinstance(node, ast.Name):
            if node.id in self.symbols:
                return self.symbols[node.id]
            if self.star and (node.id in TRANSPORT_MAKERS or node.id == CONTROLLER):
                return f"{MOTEUS}.{node.id}"
            return None
        if isinstance(node, ast.Attribute):
            name = _dotted(node)
            if name in self.symbols:
                return self.symbols[name]
            owner_module = self.module_of(node.value)
            if owner_module or self._says_moteus(node.value):
                return f"{owner_module or MOTEUS}.{node.attr}"
        return None

    @staticmethod
    def _says_moteus(node: ast.AST) -> bool:
        text = (_dotted(node) or "").lower()
        return MOTEUS in text and "driver_moteus" not in text

    def maker(self, node: ast.AST) -> str | None:
        """The transport maker ``node`` names, or None."""

        symbol = self.symbol_of(node)
        if symbol and symbol.split(".")[-1] in TRANSPORT_MAKERS:
            return symbol
        last = node.attr if isinstance(node, ast.Attribute) else (
            node.id if isinstance(node, ast.Name) else None)
        if last in DISTINCTIVE:
            return last  # moteus's own name, on whatever owner
        return None

    def is_controller(self, node: ast.AST) -> bool:
        symbol = self.symbol_of(node)
        if symbol and symbol.split(".")[-1] == CONTROLLER:
            return True
        return isinstance(node, ast.Name) and node.id in self.controller_classes

    def is_guard(self, node: ast.AST) -> bool:
        """[H3 wave 6 round 3, W6R3.2] By scope and rebinding, not by spelling: a name is the
        guard only where every binding Python could use for it is an import of driver_moteus's
        guard (or nothing binds it: the call cannot run); ``<owner>.guard_transport`` only where
        the owner is bound to nothing but an import of driver_moteus and no line of the file
        assigns to that attribute."""

        name = _dotted(node)
        if name is None:
            return False
        last = name.split(".")[-1]
        if isinstance(node, ast.Name):
            if self.local_guard_defined and node.id in GUARDS:
                return False
            found = self.scopes.bindings_of(node.id, node)
            if found is None:
                return node.id in GUARDS
            return all(how in _GUARD_IMPORTS for how in found)
        if last not in GUARDS or name in self.scopes.attribute_rebinds:
            return False
        base = node
        while isinstance(base, ast.Attribute):
            base = base.value
        if not isinstance(base, ast.Name):
            return False
        found = self.scopes.bindings_of(base.id, base)
        if found is None:  # unbound: as round 2, by the owner's text (it cannot run otherwise)
            owner = name.rsplit(".", 1)[0]
            return any(home in owner for home in GUARD_HOMES)
        return all(how == _SERVO_MODULE for how in found)

    def is_unguarded_transport(self, expression: ast.AST) -> bool:
        """[H3 wave 6 round 3, W6R3.2] A transport argument that is ``None``: the literal, or a
        name every binding of which (in its scope) is ``= None``."""

        if isinstance(expression, ast.Constant) and expression.value is None:
            return True
        if isinstance(expression, ast.Name):
            found = self.scopes.bindings_of(expression.id, expression)
            return bool(found) and all(how == _NONE for how in found)
        return False


def _annotation_nodes(tree: ast.AST) -> set[int]:
    skipped: set[int] = set()
    for node in ast.walk(tree):
        annotations = []
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            annotations.append(node.returns)
            arguments = node.args
            for argument in (*arguments.posonlyargs, *arguments.args, *arguments.kwonlyargs,
                             arguments.vararg, arguments.kwarg):
                if argument is not None:
                    annotations.append(argument.annotation)
        elif isinstance(node, ast.AnnAssign):
            annotations.append(node.annotation)
        for annotation in annotations:
            if annotation is not None:
                skipped.update(id(child) for child in ast.walk(annotation))
    return skipped


def unguarded_senders(source: str, where: str = "<source>") -> list[str]:
    """Every unguarded moteus transport and every transport-less moteus Controller in
    ``source``, as ``where:line: code (why)``."""

    tree = ast.parse(source)
    for parent in ast.walk(tree):
        for child in ast.iter_child_nodes(parent):
            child._parent = parent  # type: ignore[attr-defined]
    resolve = _Resolver(tree)
    annotations = _annotation_nodes(tree)
    guarded: set[int] = set()
    called: set[int] = set()
    assigned_alias: set[int] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            called.add(id(node.func))
            if resolve.is_guard(node.func) and node.args:
                guarded.add(id(node.args[0]))
        if isinstance(node, ast.Assign) and resolve.symbol_of(node.value):
            assigned_alias.add(id(node.value))
    found: list[str] = []

    def name(node: ast.AST, why: str) -> None:
        found.append(f"{where}:{node.lineno}: {ast.unparse(node)} ({why})")

    if resolve.local_guard_defined:
        found.append(f"{where}: a local guard_transport shadows driver_moteus's")
    for node in ast.walk(tree):
        if id(node) in annotations:
            continue
        if isinstance(node, ast.Call):
            maker = resolve.maker(node.func)
            if maker and id(node) not in guarded:
                name(node, f"{maker} made outside guard_transport(...)")
            elif resolve.is_controller(node.func):
                transport = next((keyword.value for keyword in node.keywords
                                  if keyword.arg == "transport"), None)
                spread = any(keyword.arg is None for keyword in node.keywords)
                # [H3 wave 6 round 3, W6R3.2] the 8th positional is inspected like the keyword,
                # and a * spread before it hides which argument the transport is
                starred = any(isinstance(argument, ast.Starred)
                              for argument in node.args[:CONTROLLER_TRANSPORT_POSITION + 1])
                if transport is None and len(node.args) > CONTROLLER_TRANSPORT_POSITION and \
                        not starred:
                    transport = node.args[CONTROLLER_TRANSPORT_POSITION]
                if transport is None and starred:
                    name(node, "a moteus Controller with a * spread: the lint cannot tell "
                         "which argument is its transport")
                elif transport is None:
                    name(node, "a moteus Controller with "
                         + ("only **kwargs: the lint cannot tell whether a transport is passed"
                            if spread else "no transport: moteus opens its default one, "
                            "unguarded"))
                elif resolve.is_unguarded_transport(transport):
                    name(node, "a moteus Controller with transport=None: moteus opens its "
                         "default one, unguarded")
        elif isinstance(node, (ast.Name, ast.Attribute)) and isinstance(
                getattr(node, "ctx", None), ast.Load) and id(node) not in called:
            maker = resolve.maker(node)
            if maker and not isinstance(getattr(node, "_parent", None), ast.Attribute):
                why = ("a transport maker assigned to a name: its calls are named too"
                       if id(node) in assigned_alias else
                       "a transport maker handed on as a value: the lint cannot follow it")
                name(node, why)
    # one finding per line and reason is enough
    return sorted(set(found), key=lambda line: (len(line.split(":")[0]), line))


# The words a file must contain for any rule above to name something in it (a moteus import,
# alias or literal, a name only moteus uses, or a guard of its own): a file without one is read
# but not parsed, which keeps the scan of every live tree fast without changing what it finds.
_TELLTALES = (MOTEUS, *sorted(DISTINCTIVE), "guard_transport")


def could_name_a_sender(source: str) -> bool:
    return any(word in source for word in _TELLTALES)
