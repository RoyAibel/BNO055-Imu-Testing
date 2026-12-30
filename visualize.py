# Live visualization for diagnosing bno_read
# Connect the board then simply run "python visualize.py"
# R restarts the position

import json
import sys
from pathlib import Path
import numpy as np
import pyqtgraph as pg
import pyqtgraph.opengl as gl
import serial
import serial.tools.list_ports
from PIL import Image
from pyqtgraph.Qt import QtCore, QtWidgets

IMAGES = Path(__file__).parent / "Images"
ANGLES = ("pitch", "yaw", "roll")
ACCELS = ("ax", "ay", "az")
COLORS = ("#ff6b6b", "#4ecdc4", "#ffe66d")
ARROW_SCALE = 0.05
SKY = 6

DAMPING = 0.35

def find_port():
    """
    @brief Finds the serial port that the ESP32 is connected to

    @return Device name of the first matching port, i.e. "COM5"
    """
    for p in serial.tools.list_ports.comports():
        if any(k in (p.description or "").lower() for k in ("esp32", "usb serial")):
            return p.device
    sys.exit("Device not found")

def rotation(w, x, y, z):
    """
    @brief Builds a rotation matrix from the sensors quaternion (basically black magic)
    """
    n = np.linalg.norm([w, x, y, z])
    if n == 0:
        raise ValueError("Orientation not found")
    w, x, y, z = np.array([w, x, y, z]) / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

def euler(R):
    """
    @brief Converts a rotation matrix to euler angles (in degrees)

    @return pitch, yaw, roll
    """
    pitch = np.arcsin(np.clip(R[2, 1], -1, 1))
    yaw = np.arctan2(R[0, 1], R[1, 1])
    roll = np.arctan2(-R[2, 0], R[2, 2])
    return np.degrees(pitch), np.degrees(yaw) % 360, np.degrees(roll)

def face(name, z):
    """
    @brief Loads one side of the board

    @param name  Image file name
    @param z     Tiny offset to counteract z-fighting

    @return The image item and the matrix that centers it
    """
    img = Image.open(IMAGES / name).convert("RGBA")
    img.thumbnail((512, 512))
    pixels = np.array(img)[::-1]
    if z < 0:
        pixels = pixels[:, ::-1]
    pixels = np.ascontiguousarray(pixels.transpose(1, 0, 2))

    w, h = pixels.shape[:2]
    s = 0.3 / w
    local = np.array([[s, 0, 0, -0.15], [0, s, 0, -h * s / 2], [0, 0, 1, z], [0, 0, 0, 1]])
    return gl.GLImageItem(pixels, smooth=True, glOptions="opaque"), local

class Window(QtWidgets.QWidget):
    # Possibly a minefield
    def __init__(self, ser):
        super().__init__()
        self.ser = ser
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.last_t = None
        self.setWindowTitle("IMU Visualizer")
        self.resize(1400, 700)

        graphs = pg.GraphicsLayoutWidget()
        self.angle_plot = graphs.addPlot(row=0, col=0, title="Angle (deg)")
        self.accel_plot = graphs.addPlot(row=1, col=0, title="Linear accel (m/s²)")
        self.data = {name: [0.0] * 300 for name in ANGLES + ACCELS}
        self.curves = {}
        for plot, names in ((self.angle_plot, ANGLES), (self.accel_plot, ACCELS)):
            plot.addLegend()
            for name, color in zip(names, COLORS):
                self.curves[name] = plot.plot(pen=pg.mkPen(color, width=2), name=name)

        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=1.8, elevation=22, azimuth=-60)
        self.sky = np.random.uniform(-SKY, SKY, (1500, 3))
        self.stars = gl.GLScatterPlotItem(pos=self.sky, color=(1, 1, 1, 0.35), size=2)
        self.view.addItem(self.stars)
        axes = gl.GLAxisItem()
        axes.setSize(0.5, 0.5, 0.5)
        self.view.addItem(axes)
        self.faces = [face("Top.png", 0.001), face("Bottom.png", -0.001)]
        for item, _ in self.faces:
            self.view.addItem(item)
        self.arrow = gl.GLLinePlotItem(color=(1, 0, 0, 1), width=3)
        self.view.addItem(self.arrow)
        self.draw(np.eye(3), np.zeros(3))

        layout = QtWidgets.QHBoxLayout(self)
        layout.addWidget(graphs, 1)
        layout.addWidget(self.view, 1)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(16)

    def keyPressEvent(self, e):
        if e.key() == QtCore.Qt.Key.Key_R:
            self.pos[:] = 0
            self.vel[:] = 0

    def move(self, R, acc, t):
        """
        @brief Integrates accel twice to get position
        """
        dt = 0 if self.last_t is None else max(t - self.last_t, 0)
        self.last_t = t
        self.vel += R @ acc * dt
        self.vel *= DAMPING ** dt
        self.pos += self.vel * dt

    def draw(self, R, acc):
        """
        @brief Draws the board and accel arrow and then moves the camera with them

        @note Stars keep movement visible while the camera follows the board for rotation
              ... and they look pretty damn cool
        """
        world = np.eye(4)
        world[:3, :3] = R
        world[:3, 3] = self.pos
        for item, local in self.faces:
            item.setTransform(pg.Transform3D(*(world @ local).flatten().tolist()))
        self.arrow.setData(pos=np.array([self.pos, self.pos + R @ acc * ARROW_SCALE]))
        self.stars.setData(pos=(self.sky - self.pos + SKY) % (2 * SKY) - SKY + self.pos)
        self.view.opts["center"] = pg.Vector(*self.pos.tolist())
        self.view.update()

    def tick(self):
        """
        @brief Reads every packet waiting on the serial port
        """
        while self.ser.in_waiting:
            try:
                pkt = json.loads(self.ser.readline())
                R = rotation(pkt["qw"], pkt["qx"], pkt["qy"], pkt["qz"])
                pkt.update(zip(ANGLES, euler(R)))
                acc = np.array([pkt[n] for n in ACCELS])
                t = pkt["t"] / 1000
                sys_cal, gyro, accel, mag = pkt["cal"]
                for name in self.data:
                    self.data[name] = self.data[name][1:] + [pkt[name]]
            except (ValueError, KeyError, TypeError):
                continue

            self.move(R, acc, t)
            self.draw(R, acc)
            for name, curve in self.curves.items():
                curve.setData(self.data[name])
            x, y, z = self.pos
            self.angle_plot.setTitle(f"Calibration  Sys {sys_cal}  Gyro {gyro}  Accel {accel}  Mag {mag}")
            self.accel_plot.setTitle(f"Linear accel (m/s²)   position {x:.2f}, {y:.2f}, {z:.2f} m")

def main():
    ser = serial.Serial(find_port(), 115200, timeout=0.1)
    app = pg.mkQApp("IMU Visualizer")
    win = Window(ser)
    win.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()