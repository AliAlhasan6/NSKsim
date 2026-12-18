"""Offline endpoint arithmetic. Never adjust the free sample used by a guard."""
from dataclasses import dataclass

CATEGORIES = ("diagnostic", "observer", "other")


@dataclass(frozen=True)
class Entry:
    # Path token common to all roots. None for links means a directory.
    path: str
    category: str
    device: tuple
    inode: int
    generation: str
    blocks: int
    logical: int
    links: int | None = 1
    verified: bool = True


@dataclass(frozen=True)
class Walk:
    # The same acquisition bracket as the free reading, including its endpoint.
    bracket: tuple
    entries: tuple
    complete: bool
    scope: str


def natural(value):
    return type(value) is int and value >= 0


def directory_id(fs):
    identity = (fs or {}).get("identity", {})
    directory = identity.get("directory")
    if (natural(identity.get("fsid")) and isinstance(directory, (tuple, list))
            and len(directory) == 3 and all(map(natural, directory)) and directory[2]):
        return tuple(directory)


def totals(walk, bracket, device):
    if not isinstance(walk, Walk) or walk.complete is not True or not walk.scope:
        raise ValueError("incomplete_walk")
    if walk.bracket != bracket:
        raise ValueError("unaligned_walk")
    paths, unique, names = {}, {}, {}
    allocated = dict.fromkeys(CATEGORIES, 0)
    logical = dict.fromkeys(CATEGORIES, 0)
    for item in walk.entries:
        if item.category not in allocated or item.verified is not True:
            raise ValueError("unknown_owner")
        if (item.device != device or not item.path or not item.generation
                or not natural(item.inode) or not item.inode):
            raise ValueError("unverified_identity")
        if not natural(item.blocks) or not natural(item.logical):
            raise ValueError("missing_size")
        key = item.device, item.inode
        identity = key, item.generation, item.category
        if paths.setdefault(item.path, identity) != identity:
            raise ValueError("conflicting_path")
        names.setdefault(key, set()).add(item.path)
        if key in unique:
            old = unique[key]
            if (old.category, old.generation, old.blocks, old.logical, old.links) != (
                    item.category, item.generation, item.blocks, item.logical, item.links):
                raise ValueError("conflicting_inode")
            continue
        unique[key] = item
        allocated[item.category] += item.blocks * 512
        logical[item.category] += item.logical
    for key, item in unique.items():
        if item.links is not None and (not natural(item.links) or len(names[key]) != item.links):
            raise ValueError("unresolved_links")
    return paths, allocated, logical


def filesystem_pair(before, after, first, last):
    """W3a-shaped filesystem fields plus optional synthetic Walk at each endpoint."""
    unknown = dict(state="UNKNOWN")
    if not before or not after:
        return dict(unknown, reason="unpaired_free")
    directory = directory_id(after)
    if not directory or before.get("identity") != after["identity"]:
        return dict(unknown, reason="filesystem_identity")
    if not (first and last and all(map(natural, (*first, *last)))
            and first[0] <= first[1] <= last[0] <= last[1] and first[1] < last[1]):
        return dict(unknown, reason="unordered_endpoints")
    if not all(natural(fs.get("available")) for fs in (before, after)):
        return dict(unknown, reason="unpaired_free")
    loss = before["available"] - after["available"]
    unknown.update(available_loss=loss)
    a, b = before.get("walk"), after.get("walk")
    try:
        paths, old, _ = totals(a, first, tuple(directory[:2]))
        current, new, logical = totals(b, last, tuple(directory[:2]))
    except ValueError as exc:
        return dict(unknown, reason=str(exc))
    if a.scope != b.scope or not paths.items() <= current.items():
        return dict(unknown, reason="scope_replacement_or_loss")
    growth = {k: new[k] - old[k] for k in CATEGORIES}
    return dict(state="paired", available_loss=loss, allocated=new, logical=logical,
                growth=growth, unattributed=loss - sum(growth.values()))
