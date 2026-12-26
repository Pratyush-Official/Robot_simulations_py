import time
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
import pybullet as p

DT = 1 / 240


def run(sliders, step, reset, push):
    fig, ax = plt.subplots(figsize=(8, 6))
    plt.subplots_adjust(bottom=0.4)
    graph, = ax.plot([], [])
    ax.axhline(0, color="grey", linestyle="--")
    ax.set(xlabel="time (s)", ylabel="error")

    bars = {}
    for i, (name, high, start) in enumerate(sliders):
        area = plt.axes([0.15, 0.28 - i * 0.045, 0.7, 0.03])
        bars[name] = Slider(area, name, 0, high, valinit=start)

    times, errors = [], []

    def restart(event=None):
        reset()
        times.clear()
        errors.clear()

    b1 = Button(plt.axes([0.3, 0.02, 0.15, 0.05]), "reset")
    b2 = Button(plt.axes([0.55, 0.02, 0.15, 0.05]), "push")
    b1.on_clicked(restart)
    b2.on_clicked(lambda event: push())

    restart()
    plt.show(block=False)
    now = 0.0

    while p.isConnected() and plt.fignum_exists(fig.number):
        start = time.time()
        for _ in range(8):
            values = {name: bar.val for name, bar in bars.items()}
            errors.append(step(values))
            p.stepSimulation()
            now += DT
            times.append(now)

        del times[:-1200], errors[:-1200]
        graph.set_data(times, errors)
        ax.relim()
        ax.autoscale_view()
        plt.pause(max(0.001, 8 * DT - (time.time() - start)))