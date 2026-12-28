"""Data-only edits and conservative, id-aware reconciliation of mechanical sources."""

from copy import deepcopy

from . import engine, model

_MISSING = object()


def _same(a, b):
    if a is _MISSING or b is _MISSING:
        return a is b
    # Avoid treating a JSON boolean as a number or different bindings as equal.
    return engine._identity(a) == engine._identity(b)


def _key(node, token, path):
    if type(node) is dict:
        if type(token) is str:
            return token
    if type(node) is list:
        if type(token) is int and 0 <= token < len(node):
            return token
        if type(token) is dict and set(token) == {"id"}:
            name = model._name(token["id"], path + ".id")
            keys = [i for i, row in enumerate(node) if type(row) is dict and row.get("id") == name]
            if len(keys) == 1:
                return keys[0]
            raise model.ModelError(
                "ambiguous_edit" if keys else "unknown_path",
                path,
                "Expected one existing item with this ID",
            )
    raise model.ModelError("invalid_path", path, "Use a string key, array index or {id: name}")


def lookup(document, tokens, path):
    obj = document
    for i, t in enumerate(tokens):
        field = f"{path}[{i}]"
        key = _key(obj, t, field)
        if type(obj) is dict and key not in obj:
            raise model.ModelError("unknown_path", field, "Path does not exist")
        obj = obj[key]
    return obj


def patched(source, edits):
    result = deepcopy(source)
    for i, item in enumerate(model._array(edits, "edits")):
        path = f"edits[{i}]"
        obj = model._object(item, path)
        op = model._required(obj, "op", path)
        if op not in ("replace", "add", "append", "remove", "test"):
            raise model.ModelError(
                "invalid_edit", path + ".op", "Expected replace, add, append, remove or test"
            )
        model._fields(obj, path, ("op", "path") if op == "remove" else ("op", "path", "value"))
        tokens = model._array(obj["path"], path + ".path")
        if op == "test":
            if not _same(lookup(result, tokens, path + ".path"), obj["value"]):
                raise model.ModelError("precondition", path, "Edit precondition failed")
        elif op == "append":
            target = lookup(result, tokens, path + ".path")
            if type(target) is not list:
                raise model.ModelError("invalid_edit", path, "Expected an array")
            target.append(deepcopy(obj["value"]))
        else:
            parent = lookup(result, tokens[:-1], path + ".path")
            key = _key(parent, tokens[-1], f"{path}.path[{len(tokens) - 1}]")
            if op == "add":
                if type(parent) is not dict or key in parent:
                    raise model.ModelError(
                        "key_exists", path, "Only new object members can be added"
                    )
            elif type(parent) is dict and key not in parent:
                raise model.ModelError("unknown_path", path, "Expected existing member")
            if op == "remove":
                del parent[key]
            else:
                parent[key] = deepcopy(obj["value"])
    return result


def _indexed(items):
    if any(type(x) is not dict or type(x.get("id")) is not str for x in items):
        return None
    result = {x["id"]: x for x in items}
    return result if len(result) == len(items) else None


def reconcile(base, branches):
    """Treat anonymous arrays as atomic. Preserve declared order constraints of named arrays."""
    conflicts = []

    def conflict(path, kind="concurrent_edit"):
        conflicts.append({"kind": kind, "path": deepcopy(path)})

    def resolve(old, items, path):
        edits = [x for x in items if not _same(x, old)]
        if not edits:
            return old
        if all(_same(x, edits[0]) for x in edits[1:]):
            return edits[0]
        if old is _MISSING or any(x is _MISSING for x in edits):
            conflict(path, "competing_additions" if old is _MISSING else "delete_and_edit")
            return old
        if type(old) is dict and all(type(x) is dict for x in edits):
            result = {}
            for key in sorted(set(old).union(*(set(item) for item in edits))):
                value = resolve(
                    old.get(key, _MISSING), [x.get(key, _MISSING) for x in edits], path + [key]
                )
                if value is not _MISSING:
                    result[key] = value
            return result
        if type(old) is list and all(type(x) is list for x in edits):
            maps = [_indexed(x) for x in [old, *edits]]
            if all(x is not None for x in maps):
                return ordered(maps, path)
        conflict(path)
        return old

    def ordered(maps, path):
        import heapq

        parent, *variants = maps
        values = {}
        for name in sorted(set(parent).union(*(set(item) for item in variants))):
            value = resolve(
                parent.get(name, _MISSING),
                [x.get(name, _MISSING) for x in variants],
                path + [{"id": name}],
            )
            if value is not _MISSING:
                values[name] = value
        # Every surviving entry retains the order constraints of each contributing branch.
        # Mutually inconsistent orders request a human/agent decision, never silent reordering.
        following = {name: set() for name in values}
        degree = dict.fromkeys(values, 0)
        for table in variants:
            names = [k for k in table if k in values]
            for a, b in zip(names, names[1:], strict=False):
                if b not in following[a]:
                    following[a].add(b)
                    degree[b] += 1
        available = [k for k, v in degree.items() if v == 0]
        heapq.heapify(available)
        result = []
        while available:
            key = heapq.heappop(available)
            result.append(values[key])
            for other in following[key]:
                degree[other] -= 1
                if degree[other] == 0:
                    heapq.heappush(available, other)
        if len(result) != len(values):
            conflict(path, "incompatible_order")
        return result

    result = resolve(base, branches, [])
    return deepcopy(result), conflicts
