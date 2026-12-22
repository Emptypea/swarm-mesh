"""The flight, shared by the world generator and the pilot. Metres and seconds."""
import math

GROUND = (0, -70, 3)  # ground-station antenna

# x, y, width, depth, height, facade style
BUILDINGS = [
    (-38, 0, 30, 24, 30, 0), (0, 2, 30, 26, 42, 1), (38, 4, 28, 24, 32, 2),
    (48, 95, 48, 22, 44, 0), (-46, 62, 26, 34, 20, 2), (-52, 118, 34, 26, 28, 1),
    (-88, 10, 28, 40, 24, 1), (88, 0, 30, 36, 26, 1), (100, 60, 26, 30, 18, 2),
    (-92, 74, 28, 34, 16, 0), (112, 118, 30, 30, 30, 1), (-20, 178, 40, 22, 24, 2),
    (-58, -62, 34, 22, 12, 2), (64, -64, 30, 24, 14, 0), (-104, -52, 26, 30, 18, 1),
]

# id: (pad, take-off time, waypoints, points to patrol once there, where to look)
DRONES = {
    2: ((-7, -60), 1.0, [(-14, -40, 40), (-35, 0, 54)], [], (0, 95)),
    3: ((7, -60), 9.0, [(16, -40, 40), (38, 5, 52)], [], (0, 95)),
    4: ((-3, -52), 1.5, [(-3, -42, 66), (0, 60, 62), (0, 95, 40), (0, 95, 15)], [(-9, 97, 15), (3, 93, 17)], (48, 100)),
    5: ((3, -52), 1.0, [(4, -42, 68), (55, 110, 64), (62, 142, 40), (62, 142, 12)], [(54, 146, 12), (68, 138, 15)], (-10, 150)),
}
FAILS = 2  # this relay loses power
FAIL_AT = 50.0
END = 60.0
CRUISE = 12.0


def orbit_camera():
    """Start pose and body velocity of the wide camera, circling the town slowly."""
    cx, cy, radius, rate, bearing = 6, 40, 215, 0.0045, math.radians(-52)
    x, y = cx + radius * math.cos(bearing), cy + radius * math.sin(bearing)
    return (x, y, 112, bearing + math.pi), (0, -radius * rate, 0), rate, 0.44  # pose, velocity, yaw rate, pitch
