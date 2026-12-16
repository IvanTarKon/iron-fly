"""Public kinematic joint order shared by controller and output consumers."""
LEGS = ('front_left', 'middle_left', 'rear_left', 'front_right', 'middle_right', 'rear_right')
JOINTS = tuple(f'{leg}.{joint}' for leg in LEGS for joint in ('coxa', 'femur', 'tibia'))
