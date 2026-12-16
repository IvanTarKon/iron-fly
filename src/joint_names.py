"""Public kinematic joint order shared by controller and output consumers."""
LEGS = ('front_left', 'middle_left', 'rear_left', 'front_right', 'middle_right', 'rear_right')
JOINTS = tuple(f'{leg}.{joint}' for leg in LEGS for joint in ('coxa', 'femur', 'tibia'))


def select_joints(joints):
    """Validate an explicit nonempty subset in public order."""
    if not isinstance(joints, (tuple, list)) or not joints or any(j not in JOINTS for j in joints) or len(set(joints)) != len(joints):
        raise ValueError('unique known joint names required')
    return tuple(j for j in JOINTS if j in joints)
