import math

def yaw_to_quaternion(yaw):
    '''
        Convert a yaw angle (in radians) to a quaternion representation (ENU convention).
    '''
    qz = math.sin(-yaw / 2.0)
    qw = math.cos(-yaw / 2.0)
    return (0.0, 0.0, qz, qw)

def reached_position(current_xy, target_xy, threshold):
    '''
        Check if the current position/waypoint is within a certain threshold of the target position.
    '''
    dx = current_xy[0] - target_xy[0]
    dy = current_xy[1] - target_xy[1]
    distance = math.sqrt(dx * dx + dy * dy)
    
    return distance <= threshold