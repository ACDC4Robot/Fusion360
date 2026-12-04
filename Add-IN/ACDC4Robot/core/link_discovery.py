"""Occurrence-based rigid-link discovery shared by all exporters.

A jointed occurrence owns its rigid subtree. Ownership must never overlap;
subcomponents with their own joint endpoints require a different partition.
MJCF still applies its separate live-validated geometry preflight.
"""

def items(collection):
    try:
        iterator = iter(collection)
    except TypeError:
        # A Fusion collection may expose only count/item. Do not fall back
        # after a real iterator has failed and silently accept partial data.
        if hasattr(type(collection), '__iter__'):
            raise
        return [collection.item(i) for i in range(collection.count)]
    return list(iterator)


class JointEnumerationError(ValueError):
    """Fusion could not supply a complete joint list; exporting is unsafe."""


def root_joints(root, collection_name):
    """Read a complete collection or stop, preserving the Fusion exception."""
    try:
        return items(getattr(root, collection_name))
    except Exception as exc:
        raise JointEnumerationError(
            f"Fusion could not read root.{collection_name}: {exc}. "
            "Export stopped because the joint list may be incomplete. "
            "Keep constraints intact and run the joint diagnostic script "
            "on a minimal copy of the assembly."
        ) from exc


def unique_joints(root):
    # Names and entityToken strings are not identity keys. Fusion documents that
    # different token strings can identify the same entity. Compare API objects.
    result = []
    for joint in root_joints(root, 'allJoints') + root_joints(root, 'allAsBuiltJoints'):
        if not any(joint is previous or joint == previous for previous in result):
            result.append(joint)
    return result


def has_visible_bodies(occurrence):
    """Use the same geometry visibility for discovery, preflight and MJCF."""
    if not occurrence.isLightBulbOn:
        return False
    component = occurrence.component
    if not component.isBodiesFolderLightBulbOn:
        return False
    return any(body.isLightBulbOn for body in component.bRepBodies) or any(
        body.isLightBulbOn for body in component.meshBodies
    )


def discover_links(root):
    joints = unique_joints(root)
    occurrences = items(root.allOccurrences)
    endpoints = {}
    errors = []
    for joint in joints:
        for occurrence in (joint.occurrenceOne, joint.occurrenceTwo):
            if occurrence is None:
                errors.append(f"Joint {joint.name} connects to root/ground; use a base_link occurrence.")
                continue
            if not occurrence.isLightBulbOn:
                errors.append(f"Joint {joint.name} references hidden occurrence {occurrence.fullPathName}.")
            endpoints.setdefault(occurrence.fullPathName, occurrence)
    if not joints:
        links = [
            occurrence for occurrence in occurrences
            if has_visible_bodies(occurrence) and occurrence.childOccurrences.count == 0
        ]
        return links, joints

    roots = list(endpoints)
    for path in roots:
        for other in roots:
            if path != other and path.startswith(other + '+'):
                errors.append(f"Overlapping link subtrees {other} and {path}; move joint endpoints to non-overlapping link components.")
    for occurrence in occurrences:
        if not has_visible_bodies(occurrence):
            continue
        path = occurrence.fullPathName
        owners = [owner for owner in roots if path == owner or path.startswith(owner + '+')]
        if len(owners) != 1:
            errors.append(f"Visible geometry {path} must belong to exactly one jointed link subtree; found {len(owners)}.")
    if errors:
        raise ValueError('\n'.join(dict.fromkeys(errors)))
    return list(endpoints.values()), joints
