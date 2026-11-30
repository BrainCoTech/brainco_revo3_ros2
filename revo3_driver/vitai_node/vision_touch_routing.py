"""Resolve sensor ownership without depending on USB enumeration order."""

from collections import Counter


def resolve_devices(hands, discovered, configured):
    """Return {side: [SN]}, {side: error}. hands contains active vision hands.

    Configured lists are authoritative; otherwise descriptors are candidates.
    An ambiguous device is never assigned to either hand.
    """
    available = set(discovered)
    result = {}
    errors = {}
    for side, candidates in hands.items():
        explicit = [sn for sn in configured.get(side, []) if sn]
        if explicit:
            missing = set(explicit) - available
            if missing:
                errors[side] = f"Configured sensors not discovered: {sorted(missing)}"
            result[side] = sorted(set(explicit) & available)
        else:
            result[side] = sorted(set(candidates) & available)

    # The only identity-free inference: one known hand and one physical sensor.
    # Do not apply it when explicit mapping or firmware candidates contradict it.
    if len(hands) == 1 and len(available) == 1:
        side = next(iter(hands))
        reserved_elsewhere = {
            sn for owner, sns in configured.items() if owner != side for sn in sns if sn}
        if (not configured.get(side) and not hands[side]
                and not (available & reserved_elsewhere)):
            result[side] = sorted(available)

    owners = Counter(sn for serials in result.values() for sn in serials)
    for side in hands:
        collisions = [sn for sn in result[side] if owners[sn] > 1]
        if collisions:
            result[side] = [sn for sn in result[side] if owners[sn] == 1]
            errors[side] = f"Sensor claimed by both hands: {collisions}"
        if not result[side] and side not in errors:
            errors[side] = (
                "No unambiguous sensor identity. Firmware touch_serial_numbers "
                "must match ViTai SN, or set this hand's serial_numbers in "
                "config/vitai_sensor.yaml. USB order is not a hand identity."
            )
    return result, errors
