"""Writes the Gazebo world (SDF, meshes, textures) into a directory."""
import math
import random
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from scenario import BUILDINGS, DRONES, GROUND, orbit_camera

out = Path(sys.argv[1]).resolve()
out.mkdir(parents=True, exist_ok=True)
rng = random.Random(4)
nrng = np.random.default_rng(4)
HALF = 600  # terrain half size
WIDE_FOV = 1.03
PAINT = 256  # half size of the painted town map
ROADS_X, ROADS_Y = [-68, 19, 68], [-32, 38, 160]


def on_road(x, y, margin=6):
    return any(abs(x - r) < margin for r in ROADS_X) or any(abs(y - r) < margin for r in ROADS_Y)


def near_building(x, y, margin):
    return any(abs(x - b[0]) < b[2] / 2 + margin and abs(y - b[1]) < b[3] / 2 + margin for b in BUILDINGS)


def grass(n, seed):
    r = np.random.default_rng(seed)
    img = np.zeros((n, n))
    for cells, weight in ((8, 0.5), (32, 0.3), (128, 0.25), (n, 0.3)):
        layer = Image.fromarray((r.random((cells, cells)) * 255).astype("uint8")).resize((n, n), Image.BICUBIC)
        img += np.asarray(layer) / 255 * weight
    img = (img - img.mean())[..., None]
    return np.clip(np.array([88, 112, 58]) + img * np.array([75, 70, 45]), 0, 255).astype("uint8")


def town_map():
    n, k = 4096, 4096 / (2 * PAINT)
    im = Image.fromarray(grass(n, 1))
    d = ImageDraw.Draw(im)
    px = lambda x, y: ((x + PAINT) * k, (PAINT - y) * k)

    def rect(x0, y0, x1, y1, color):
        (a, b), (c, e) = px(x0, y1), px(x1, y0)
        d.rectangle((a, b, c, e), fill=color)

    for x in ROADS_X:
        rect(x - 6.5, -PAINT, x + 6.5, PAINT, (150, 148, 142))
    for y in ROADS_Y:
        rect(-PAINT, y - 6.5, PAINT, y + 6.5, (150, 148, 142))
    for x in ROADS_X:
        rect(x - 4.5, -PAINT, x + 4.5, PAINT, (66, 68, 72))
    for y in ROADS_Y:
        rect(-PAINT, y - 4.5, PAINT, y + 4.5, (66, 68, 72))
    for s in range(-PAINT, PAINT, 7):
        for x in ROADS_X:
            if not on_road(1e9, s, 7):
                rect(x - 0.15, s, x + 0.15, s + 3, (225, 222, 205))
        for y in ROADS_Y:
            if not on_road(s, 1e9, 7):
                rect(s, y - 0.15, s + 3, y + 0.15, (225, 222, 205))
    for b in BUILDINGS:
        rect(b[0] - b[2] / 2 - 3, b[1] - b[3] / 2 - 3, b[0] + b[2] / 2 + 3, b[1] + b[3] / 2 + 3, (164, 160, 150))
    rect(-13, -78, 13, -46, (120, 122, 126))
    for (x, y), *_ in DRONES.values():
        (a, b), r = px(x, y), 1.8 * k
        d.ellipse((a - r, b - r, a + r, b + r), outline=(250, 250, 250), width=3)
    im.filter(ImageFilter.GaussianBlur(0.6)).save(out / "town.png")
    Image.fromarray(grass(1024, 2)).save(out / "grass.png")


def facade(style, name):
    """One window bay, 4 m by 3.5 m, repeated; 8x8 bays so that lit rooms vary."""
    wall = [(176, 128, 100), (190, 192, 194), (212, 198, 168)][style]
    s = 64
    im = Image.new("RGB", (8 * s, 8 * s), wall)
    d = ImageDraw.Draw(im)
    for i in range(8):
        for j in range(8):
            x, y = i * s, j * s
            d.rectangle((x, y + s - 5, x + s, y + s), fill=tuple(int(c * 0.8) for c in wall))
            glass = rng.choice([(62, 82, 100), (74, 96, 114), (52, 68, 84), (196, 178, 128)] if rng.random() < 0.5 else [(66, 86, 104)])
            pad = 4 if style == 1 else 14
            d.rectangle((x + pad, y + 10, x + s - pad, y + s - 14), fill=glass)
            d.line((x + s / 2, y + 10, x + s / 2, y + s - 14), fill=tuple(int(c * 0.7) for c in wall), width=3)
    arr = np.asarray(im).astype(int) + nrng.integers(-5, 6, (8 * s, 8 * s, 1))
    Image.fromarray(np.clip(arr, 0, 255).astype("uint8")).save(out / name)


class Obj:
    def __init__(self, name, texture=None, color=(1, 1, 1)):
        self.name, self.v, self.t, self.n, self.f = name, [], [], [], []
        (out / f"{name}.mtl").write_text(
            f"newmtl m\nKa {color[0]} {color[1]} {color[2]}\nKd {color[0]} {color[1]} {color[2]}\nKs 0 0 0\n" + (f"map_Kd {texture}\n" if texture else ""))

    def face(self, pts, uvs=None, normal=None):
        a, b, c = (np.array(p, float) for p in pts[:3])
        n = normal if normal is not None else np.cross(b - a, c - a)
        n = np.array(n, float) / (np.linalg.norm(n) or 1)
        base = len(self.v) + 1
        self.v += pts
        self.t += uvs or [(0, 0)] * len(pts)
        self.n.append(n)
        for i in range(1, len(pts) - 1):
            self.f.append((base, base + i, base + i + 1, len(self.n)))

    def save(self):
        with open(out / f"{self.name}.obj", "w") as f:
            f.write(f"mtllib {self.name}.mtl\nusemtl m\n")
            f.writelines("v %.3f %.3f %.3f\n" % tuple(p) for p in self.v)
            f.writelines("vt %.4f %.4f\n" % tuple(p) for p in self.t)
            f.writelines("vn %.4f %.4f %.4f\n" % tuple(p) for p in self.n)
            f.writelines(f"f {a}/{a}/{n} {b}/{b}/{n} {c}/{c}/{n}\n" for a, b, c, n in self.f)


def height(x, y):
    r = math.hypot(x, y - 40)
    rise = max(0, min((r - 230) / 260, 1)) ** 1.5
    return rise * (45 + 28 * math.sin(x / 71 + 1) * math.cos(y / 83) + 14 * math.sin(x / 31) * math.sin(y / 37 + 2))


def terrain():
    inner = Obj("town", "town.png")
    outer = Obj("hills", "grass.png")
    step = 16
    for x in range(-HALF, HALF, step):
        for y in range(-HALF, HALF, step):
            pts = [(a, b, height(a, b)) for a, b in ((x, y), (x + step, y), (x + step, y + step), (x, y + step))]
            if -PAINT <= x < PAINT and -PAINT <= y < PAINT and x + step <= PAINT and y + step <= PAINT:
                inner.face(pts, [((p[0] + PAINT) / (2 * PAINT), (p[1] + PAINT) / (2 * PAINT)) for p in pts])
            else:
                outer.face(pts, [(p[0] / 90, p[1] / 90) for p in pts])
    inner.save()
    outer.save()


def buildings():
    walls = [Obj(f"walls{i}", f"facade{i}.png") for i in range(3)]
    roofs = Obj("roofs", color=(0.42, 0.42, 0.44))
    for x, y, w, d, h, style in BUILDINGS:
        c = [(x - w / 2, y - d / 2), (x + w / 2, y - d / 2), (x + w / 2, y + d / 2), (x - w / 2, y + d / 2)]
        for i in range(4):
            a, b = c[i], c[(i + 1) % 4]
            u, v, o = round(math.dist(a, b) / 4) / 8, round(h / 3.5) / 8, rng.randrange(8) / 8
            walls[style].face([(*a, 0), (*b, 0), (*b, h), (*a, h)], [(o, 0), (o + u, 0), (o + u, v), (o, v)])
        boxes = [(x, y, w + 0.8, d + 0.8, h, h + 0.7)]
        for _ in range(3):  # plant rooms
            bw, bd = rng.uniform(2, 6), rng.uniform(2, 5)
            boxes.append((x + rng.uniform(-w / 3, w / 3), y + rng.uniform(-d / 3, d / 3), bw, bd, h, h + rng.uniform(1.5, 3)))
        for bx, by, bw, bd, z0, z1 in boxes:
            q = [(bx - bw / 2, by - bd / 2), (bx + bw / 2, by - bd / 2), (bx + bw / 2, by + bd / 2), (bx - bw / 2, by + bd / 2)]
            roofs.face([(*p, z1) for p in q])
            for i in range(4):
                a, b = q[i], q[(i + 1) % 4]
                roofs.face([(*a, z0), (*b, z0), (*b, z1), (*a, z1)])
    for o in walls + [roofs]:
        o.save()


def trees():
    trunks = Obj("trunks", color=(0.33, 0.24, 0.16))
    shades = [Obj("leaves0", color=(0.13, 0.27, 0.12)), Obj("leaves1", color=(0.20, 0.36, 0.14)), Obj("leaves2", color=(0.30, 0.40, 0.15))]

    def ring(x, y, z, r, n, jitter=0.0):
        return [(x + r * math.cos(2 * math.pi * i / n) * (1 + rng.uniform(-jitter, jitter)),
                 y + r * math.sin(2 * math.pi * i / n) * (1 + rng.uniform(-jitter, jitter)), z) for i in range(n)]

    def loft(obj, rings):
        for lo, hi in zip(rings, rings[1:]):
            n = len(lo)
            for i in range(n):
                obj.face([lo[i], lo[(i + 1) % n], hi[(i + 1) % n], hi[i]])

    placed = 0
    while placed < 620:
        forest = placed >= 170
        if forest:
            a, r = rng.uniform(0, 2 * math.pi), rng.uniform(170, 430)
            x, y = r * math.cos(a), 40 + r * math.sin(a)
        else:
            x, y = rng.uniform(-150, 150), rng.uniform(-110, 200)
        if on_road(x, y, 8) and abs(x) < PAINT and abs(y) < PAINT or near_building(x, y, 5):
            continue
        if abs(x) < 24 and -95 < y < -35 or math.hypot(x - 0, y - 95) < 14 or math.hypot(x - 61, y - 142) < 14:
            continue  # launch area and patrol areas
        z, h = height(x, y) - 0.3, rng.uniform(6, 12)
        loft(trunks, [ring(x, y, z, 0.28, 5), ring(x, y, z + h * 0.4, 0.2, 5)])
        if rng.random() < (0.75 if forest else 0.3):  # conifer
            for k in range(3):
                base = z + h * (0.2 + 0.24 * k)
                loft(shades[0], [ring(x, y, base, h * (0.26 - 0.06 * k), 7, 0.12), ring(x, y, base + h * 0.36, 0.05, 7)])
        else:  # broadleaf
            r, m = h * rng.uniform(0.28, 0.38), z + h * 0.68
            loft(rng.choice(shades[1:]), [ring(x, y, m + r * math.sin(t), max(0.05, r * math.cos(t)), 8, 0.14) for t in (-1.4, -0.8, -0.2, 0.4, 0.95, 1.5)])
        placed += 1
    for o in [trunks] + shades:
        o.save()


def visual(name, geometry, color, pose="0 0 0 0 0 0", extra=""):
    c = " ".join(map(str, color))
    return f"<visual name='{name}'><pose>{pose}</pose><geometry>{geometry}</geometry><material><ambient>{c}</ambient><diffuse>{c}</diffuse>{extra}</material></visual>"


def mesh_model(name, texture=None, rough=1.0):
    pbr = f"<material><diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient><pbr><metal><albedo_map>{texture}</albedo_map><roughness>{rough}</roughness><metalness>0</metalness></metal></pbr></material>" if texture else ""
    return f"<visual name='{name}'><geometry><mesh><uri>{out}/{name}.obj</uri></mesh></geometry>{pbr}</visual>"


def camera(name, w, h, fps, fov, pose="0 0 0 0 0 0"):
    return f"""<sensor name='{name}' type='camera'><pose>{pose}</pose><update_rate>{fps}</update_rate><always_on>1</always_on><topic>/{name}</topic>
<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height></image><clip><near>0.3</near><far>1500</far></clip></camera></sensor>"""


BODY = {2: (0.95, 0.45, 0.1, 1), 3: (0.95, 0.75, 0.1, 1), 4: (0.1, 0.75, 0.8, 1), 5: (0.85, 0.25, 0.8, 1)}


def drone(i):
    """Dynamics are the standard 1.5 kg X3 quadcopter; the body is drawn 4x larger to be visible."""
    (x, y), *_ = DRONES[i]
    ns = f"drone{i}"
    rotors = [(0.13, -0.22, 1), (-0.13, 0.2, 1), (0.13, 0.22, -1), (-0.13, -0.2, -1)]
    s = f"<model name='{ns}'><pose>{x} {y} 0.25 0 0 1.5708</pose><link name='base_link'><inertial><mass>1.5</mass><inertia><ixx>0.0347563</ixx><iyy>0.07</iyy><izz>0.0977</izz></inertia></inertial>"
    s += "<collision name='c'><geometry><box><size>0.5 0.5 0.4</size></box></geometry></collision>"
    s += visual("hull", "<box><size>1.1 0.6 0.32</size></box>", BODY[i], "0 0 0.25 0 0 0") + visual("top", "<box><size>0.6 0.4 0.2</size></box>", (0.1, 0.1, 0.12, 1), "0 0 0.48 0 0 0")
    for k, a in enumerate((0.785, -0.785)):
        s += visual(f"arm{k}", "<box><size>2.7 0.12 0.1</size></box>", (0.15, 0.15, 0.17, 1), f"0 0 0.3 0 0 {a}")
    for k, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        s += visual(f"disc{k}", "<cylinder><radius>0.62</radius><length>0.03</length></cylinder>", (0.85, 0.87, 0.9, 1), f"{sx*0.95} {sy*0.95} 0.45 0 0 0")
        s += visual(f"leg{k}", "<box><size>0.06 0.06 0.4</size></box>", (0.15, 0.15, 0.17, 1), f"{sx*0.4} {sy*0.25} 0 0 0 0")
    if i in (4, 5):
        s += camera(f"cam{i}", 320, 240, 10, 1.25, "0.75 0 0.1 0 0.2 0")
    s += "</link>"
    for k, (rx, ry, _) in enumerate(rotors):
        s += f"""<link name='rotor_{k}'><pose>{rx} {ry} 0.023 0 0 0</pose><inertial><mass>0.005</mass><inertia><ixx>9.75e-07</ixx><iyy>4.17041e-05</iyy><izz>4.26041e-05</izz></inertia></inertial></link>
<joint name='rotor_{k}_joint' type='revolute'><child>rotor_{k}</child><parent>base_link</parent><axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>"""
    for k, (_, _, turn) in enumerate(rotors):
        s += f"""<plugin filename='gz-sim-multicopter-motor-model-system' name='gz::sim::systems::MulticopterMotorModel'><robotNamespace>{ns}</robotNamespace><jointName>rotor_{k}_joint</jointName><linkName>rotor_{k}</linkName>
<turningDirection>{'ccw' if turn > 0 else 'cw'}</turningDirection><timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown><maxRotVelocity>800.0</maxRotVelocity><motorConstant>8.54858e-06</motorConstant><momentConstant>0.016</momentConstant>
<commandSubTopic>gazebo/command/motor_speed</commandSubTopic><actuator_number>{k}</actuator_number><rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient><motorSpeedPubTopic>motor_speed/{k}</motorSpeedPubTopic><rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType></plugin>"""
    s += f"""<plugin filename='gz-sim-multicopter-control-system' name='gz::sim::systems::MulticopterVelocityControl'><robotNamespace>{ns}</robotNamespace><commandSubTopic>cmd_vel</commandSubTopic><enableSubTopic>enable</enableSubTopic><comLinkName>base_link</comLinkName>
<velocityGain>2.7 2.7 2.7</velocityGain><attitudeGain>2 3 0.15</attitudeGain><angularRateGain>0.4 0.52 0.18</angularRateGain><maximumLinearAcceleration>3 3 3</maximumLinearAcceleration><rotorConfiguration>"""
    for k, (_, _, turn) in enumerate(rotors):
        s += f"<rotor><jointName>rotor_{k}_joint</jointName><forceConstant>8.54858e-06</forceConstant><momentConstant>0.016</momentConstant><direction>{turn}</direction></rotor>"
    s += f"</rotorConfiguration></plugin>{odometry(50)}</model>"
    return s


def odometry(hz):
    return f"<plugin filename='gz-sim-odometry-publisher-system' name='gz::sim::systems::OdometryPublisher'><dimensions>3</dimensions><odom_publish_frequency>{hz}</odom_publish_frequency></plugin>"


town_map()
for i in range(3):
    facade(i, f"facade{i}.png")
terrain()
buildings()
trees()

(x, y, z, yaw), vel, rate, pitch = orbit_camera()
collisions = "".join(f"<collision name='b{i}'><pose>{b[0]} {b[1]} {b[4]/2} 0 0 0</pose><geometry><box><size>{b[2]} {b[3]} {b[4]}</size></box></geometry></collision>" for i, b in enumerate(BUILDINGS))
gx, gy, gz = GROUND
station = visual("mast", "<cylinder><radius>0.18</radius><length>3</length></cylinder>", (0.2, 0.2, 0.22, 1), f"{gx} {gy} 1.5 0 0 0") + visual("head", "<box><size>0.9 0.9 0.6</size></box>", (0.95, 0.95, 0.95, 1), f"{gx} {gy} 3 0 0 0") + visual("van", "<box><size>4.6 2 2</size></box>", (0.92, 0.93, 0.95, 1), f"{gx+5} {gy-3} 1.2 0 0 0") + visual("glass", "<box><size>1 1.9 0.8</size></box>", (0.1, 0.13, 0.16, 1), f"{gx+7.2} {gy-3} 1.6 0 0 0")
sdf = f"""<sdf version='1.10'><world name='town'>
<physics name='p' type='ode'><max_step_size>0.004</max_step_size><real_time_factor>0.18</real_time_factor></physics>
<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
<plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
<scene><sky/><ambient>0.55 0.58 0.62 1</ambient><background>0.62 0.75 0.88 1</background><shadows>true</shadows></scene>
<light type='directional' name='sun'><cast_shadows>true</cast_shadows><pose>0 0 200 0 0 0</pose><direction>-0.55 0.45 -0.7</direction><diffuse>1 0.96 0.88 1</diffuse><specular>0.2 0.2 0.2 1</specular></light>
<model name='scenery'><static>true</static><link name='l'><collision name='floor'><geometry><plane><size>1200 1200</size></plane></geometry></collision>{collisions}
{mesh_model('town', out / 'town.png')}{mesh_model('hills', out / 'grass.png')}{''.join(mesh_model(f'walls{i}', out / f'facade{i}.png', 0.7) for i in range(3))}{''.join(mesh_model(n) for n in ('roofs', 'trunks', 'leaves0', 'leaves1', 'leaves2'))}{station}</link></model>
{''.join(drone(i) for i in DRONES)}
<model name='wide'><pose>{x} {y} {z} 0 0 {yaw}</pose><link name='l'><gravity>false</gravity><inertial><mass>1</mass></inertial>{camera('wide', 1280, 720, 30, WIDE_FOV, f'0 0 0 0 {pitch} 0')}</link>
<plugin filename='gz-sim-velocity-control-system' name='gz::sim::systems::VelocityControl'><initial_linear>{vel[0]} {vel[1]} {vel[2]}</initial_linear><initial_angular>0 0 {rate}</initial_angular></plugin>{odometry(50)}</model>
<model name='closeups'><static>true</static><link name='l'>{camera('launch', 1280, 720, 30, 0.95, '-19 -86 7 0 0.06 1.02')}{camera('relay', 480, 360, 30, 0.8, '-62 -30 60 0 0.28 0.84')}</link></model>
</world></sdf>"""
(out / "world.sdf").write_text(sdf)
(out / "buildings.txt").write_text("".join("%g %g %g %g %g\n" % b[:5] for b in BUILDINGS))
(out / "camera.json").write_text('{"pitch":%g,"fov":%g}' % (pitch, WIDE_FOV))
print("world written to", out)
