import math
import time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
import pybullet as p

DT, R, L = 1 / 240, 0.05, 0.30          # timestep, wheel radius, wheel spacing
offsets = np.linspace(-0.14, 0.14, 15)  # 15 sensors, + means left


# ================= robot =================
def part(geom, color, xyz=(0, 0, 0), rpy=(0, 0, 0), solid=False):
    o = f'<origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}" rpy="{rpy[0]} {rpy[1]} {rpy[2]}"/>'
    g = f'<geometry>{geom}</geometry>'
    name = color.replace(" ", "_")
    out = f'<visual>{o}{g}<material name="{name}"><color rgba="{color}"/></material></visual>'
    return out + (f'<collision>{o}{g}</collision>' if solid else "")


def link(name, mass, parts, xyz, joint="fixed"):
    i = mass * 0.004
    axis = '<axis xyz="0 1 0"/>' if joint == "continuous" else ""
    return f'''<link name="{name}"><inertial><mass value="{mass}"/>
    <inertia ixx="{i}" iyy="{i}" izz="{i}" ixy="0" ixz="0" iyz="0"/></inertial>{parts}</link>
    <joint name="{name}_j" type="{joint}"><parent link="base"/><child link="{name}"/>
    <origin xyz="{xyz[0]} {xyz[1]} {xyz[2]}"/>{axis}</joint>'''


def cyl(r, h):
    return f'<cylinder radius="{r}" length="{h}"/>'


def box(x, y, z):
    return f'<box size="{x} {y} {z}"/>'


def wheel(name, y):
    s = 1 if y > 0 else -1
    flat = (1.5708, 0, 0)
    parts = (part(cyl(R, 0.035), "0.08 0.08 0.08 1", rpy=flat, solid=True)
             + part(cyl(0.028, 0.038), "0.95 0.75 0.1 1", rpy=flat)
             + part(box(0.075, 0.004, 0.01), "0.1 0.1 0.1 1", (0, s * 0.021, 0)))
    return link(name, 0.1, parts, (-0.05, y, -0.02), "continuous")


body = (part(cyl(0.13, 0.05), "0.12 0.14 0.18 1", solid=True)
        + part(cyl(0.11, 0.012), "0.1 0.55 0.85 1", (0, 0, 0.032))
        + part(box(0.08, 0.06, 0.025), "0.1 0.45 0.2 1", (-0.02, 0, 0.05))
        + part(cyl(0.012, 0.07), "0.7 0.7 0.7 1", (-0.07, 0, 0.07))
        + part(cyl(0.035, 0.025), "0.9 0.25 0.1 1", (-0.07, 0, 0.115))
        + part(box(0.09, 0.03, 0.01), "0.5 0.5 0.5 1", (0.16, 0, -0.012))
        + part(box(0.035, 0.31, 0.012), "0.05 0.05 0.05 1", (0.2, 0, -0.02)))

urdf = ('<robot name="bot"><link name="base"><inertial><mass value="1"/>'
        '<inertia ixx="0.005" iyy="0.005" izz="0.008" ixy="0" ixz="0" iyz="0"/></inertial>'
        + body + '</link>'
        + wheel("left", L / 2) + wheel("right", -L / 2)
        + link("caster", 0.05, part('<sphere radius="0.02"/>', "0.8 0.8 0.8 1", solid=True),
               (0.11, 0, -0.05))
        + "".join(link(f"led{i}", 0.001, part('<sphere radius="0.008"/>', "0.3 0 0 1"),
                       (0.2, float(y), -0.008)) for i, y in enumerate(offsets))
        + '</robot>')

with open("bot_pro.urdf", "w") as f:
    f.write(urdf)

# ================= world =================
p.connect(p.GUI)
p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
p.setGravity(0, 0, -9.81)
floor = p.createCollisionShape(p.GEOM_BOX, halfExtents=[5, 5, 0.1])
look = p.createVisualShape(p.GEOM_BOX, halfExtents=[5, 5, 0.1], rgbaColor=[0.93, 0.93, 0.9, 1])
p.createMultiBody(0, floor, look, [0, 0, -0.1])

robot = p.loadURDF("bot_pro.urdf", [0, 0, 0.072], flags=p.URDF_USE_INERTIA_FROM_FILE)
for j in (0, 1):
    p.changeDynamics(robot, j, lateralFriction=1.0)
p.changeDynamics(robot, 2, lateralFriction=0.0)

# ================= UI =================
fig, (pad, graph_ax) = plt.subplots(1, 2, figsize=(13, 7))
plt.subplots_adjust(bottom=0.33)
pad.set(xlim=(-3, 3), ylim=(-3, 3), aspect="equal", title="DRAW HERE (hold and drag)")
track_plot, = pad.plot([], [], "k", lw=4)
trail_plot, = pad.plot([], [], "r", lw=1)
dot, = pad.plot([], [], "go", ms=9)
graph_ax.set(ylim=(-0.16, 0.16), xlabel="time (s)", ylabel="error (m)", title="PID error")
graph_ax.axhline(0, color="gray", ls="--")
err_plot, = graph_ax.plot([], [])


def slider(y, name, high, start):
    return Slider(plt.axes([0.2, y, 0.65, 0.025]), name, 0, high, valinit=start)


kp = slider(0.23, "Kp", 100, 25)
ki = slider(0.19, "Ki", 30, 0)
kd = slider(0.15, "Kd", 10, 1.5)
speed = slider(0.11, "speed", 2, 0.7)
brake = slider(0.07, "curve braking", 1, 0.5)

S = dict(raw=[], drawing=False, track=None, run=False, closed=False, bodies=[])


def reset(event=None):
    S.update(run=False, integral=0, last=0, deriv=0, now=0, dist=0,
             times=[], errors=[], trail=[])
    tr = S["track"]
    if tr is None:
        return
    d = tr[10] - tr[0]
    yaw = math.atan2(d[1], d[0])
    x = tr[0, 0] - 0.2 * math.cos(yaw)   # put the sensors on the start
    y = tr[0, 1] - 0.2 * math.sin(yaw)
    p.resetBasePositionAndOrientation(robot, [x, y, 0.072], p.getQuaternionFromEuler([0, 0, yaw]))
    p.resetBaseVelocity(robot, [0, 0, 0], [0, 0, 0])
    for j in (0, 1):
        p.resetJointState(robot, j, 0, 0)


def clear(event=None):
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
    for b in S["bodies"]:
        p.removeBody(b)
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
    S.update(bodies=[], raw=[], track=None)
    track_plot.set_data([], [])
    reset()


def build_track():
    pts = np.array(S["raw"])
    if len(pts) < 5:
        return
    step = np.hypot(*np.diff(pts, axis=0).T)
    pts = pts[np.r_[True, step > 0]]
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    if s[-1] < 0.5:
        return
    u = np.arange(0, s[-1], 0.01)            # one point every 1 cm
    tr = np.column_stack((np.interp(u, s, pts[:, 0]), np.interp(u, s, pts[:, 1])))
    closed = np.linalg.norm(tr[0] - tr[-1]) < 0.35
    kernel = np.ones(15) / 15                # smooth out shaky hands
    padded = np.pad(tr, ((7, 7), (0, 0)), mode="wrap" if closed else "edge")
    tr = np.column_stack([np.convolve(padded[:, k], kernel, "valid") for k in (0, 1)])
    S.update(track=tr, closed=closed)

    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 0)
    for i in range(0, len(tr) - 5, 5):
        a, b = tr[i], tr[i + 5]
        d, mid = b - a, (a + b) / 2
        v = p.createVisualShape(p.GEOM_BOX, halfExtents=[np.linalg.norm(d) / 2 + 0.008, 0.025, 0.001],
                                rgbaColor=[0.02, 0.02, 0.02, 1])
        S["bodies"].append(p.createMultiBody(0, -1, v, [mid[0], mid[1], 0.002],
                           p.getQuaternionFromEuler([0, 0, math.atan2(d[1], d[0])])))
    p.configureDebugVisualizer(p.COV_ENABLE_RENDERING, 1)
    track_plot.set_data(tr[:, 0], tr[:, 1])
    reset()


def press(e):
    if e.inaxes == pad:
        clear()
        S.update(drawing=True, raw=[(e.xdata, e.ydata)])


def move(e):
    if S["drawing"] and e.inaxes == pad:
        S["raw"].append((e.xdata, e.ydata))
        track_plot.set_data(*zip(*S["raw"]))


def release(e):
    if S["drawing"]:
        S["drawing"] = False
        build_track()


fig.canvas.mpl_connect("button_press_event", press)
fig.canvas.mpl_connect("motion_notify_event", move)
fig.canvas.mpl_connect("button_release_event", release)


def start_stop(event):
    if S["track"] is not None:
        S["run"] = not S["run"]


buttons = []
for x, name, action in ((0.3, "start / stop", start_stop), (0.45, "reset", reset), (0.6, "clear", clear)):
    btn = Button(plt.axes([x, 0.01, 0.12, 0.045]), name)
    btn.on_clicked(action)
    buttons.append(btn)


# ================= control =================
def control():
    pos, orn = p.getBasePositionAndOrientation(robot)
    yaw = p.getEulerFromQuaternion(orn)[2]
    c, s = math.cos(yaw), math.sin(yaw)
    sx = pos[0] + 0.2 * c - offsets * s
    sy = pos[1] + 0.2 * s + offsets * c
    tr = S["track"]
    d = np.hypot(sx[:, None] - tr[:, 0], sy[:, None] - tr[:, 1]).min(axis=1)
    seen = np.clip(1 - d / 0.04, 0, 1)
    lost = seen.sum() == 0
    error = math.copysign(0.14, S["last"]) if lost else float((seen * offsets).sum() / seen.sum())

    S["integral"] = max(-0.5, min(0.5, S["integral"] + error * DT))
    S["deriv"] += 0.2 * ((error - S["last"]) / DT - S["deriv"])  # filtered D
    S["last"] = error
    turn = kp.val * error + ki.val * S["integral"] + kd.val * S["deriv"]
    turn = max(-8, min(8, turn))
    v = 0.08 if lost else speed.val * (1 - brake.val * min(1, abs(error) / 0.14))

    for j, side in ((0, -1), (1, 1)):
        p.setJointMotorControl2(robot, j, p.VELOCITY_CONTROL,
                                targetVelocity=(v + side * turn * L / 2) / R, force=1)

    S["dist"] += v * DT
    end_gap = math.hypot(sx[7] - tr[-1, 0], sy[7] - tr[-1, 1])
    if not S["closed"] and end_gap < 0.06 and S["dist"] > 0.7 * len(tr) * 0.01:
        S["run"] = False                     # reached the finish
    return error, seen


# ================= main loop =================
plt.show(block=False)
reset()               
previous = time.time()

while p.isConnected() and plt.fignum_exists(fig.number):
    now = time.time()
    steps = int(min(now - previous, 0.15) / DT)
    previous = now
    seen = None

    for _ in range(steps):
        if S["run"]:
            error, seen = control()
            S["now"] += DT
            S["times"].append(S["now"])
            S["errors"].append(error)
        else:
            for j in (0, 1):
                p.setJointMotorControl2(robot, j, p.VELOCITY_CONTROL, targetVelocity=0, force=1)
        p.stepSimulation()

    if seen is not None:
        for i, val in enumerate(seen):       # LEDs light up over the line
            p.changeVisualShape(robot, 3 + i, rgbaColor=[0.3 + 0.7 * val, val, 0, 1])

    pos = p.getBasePositionAndOrientation(robot)[0]
    p.resetDebugVisualizerCamera(1.4, 0, -55, pos)
    if S["track"] is not None:
        dot.set_data([pos[0]], [pos[1]])
        if S["run"]:
            S["trail"] = (S["trail"] + [pos[:2]])[-600:]
    else:
        dot.set_data([], [])
    trail_plot.set_data(*(zip(*S["trail"]) if S["trail"] else ([], [])))

    S["times"], S["errors"] = S["times"][-1200:], S["errors"][-1200:]
    err_plot.set_data(S["times"], S["errors"])
    left = S["times"][0] if S["times"] else 0
    graph_ax.set_xlim(left, left + 5)
    plt.pause(0.01)

if p.isConnected():
    p.disconnect()