# --- Live-plot fra Arduino: 5 IMU (p0..p4, r0..r4) ---
import matplotlib
matplotlib.use("TkAgg")  # VIKTIG: interaktiv backend før pyplot import

import re, time, serial, numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
from matplotlib.widgets import Button
axbtn = plt.axes([0.86, 0.02, 0.12, 0.06])  # x,y,w,h i fig-prosent
btn = Button(axbtn, 'Reset (Z)')

def on_click(_):
    ser.write(b'z\n'); ser.flush()
    print("Sent 'z' to Arduino (reset).")

btn.on_clicked(on_click)

PORT="COM10"      # <-- riktig COM-port her
BAUD=115200

# IMU-posisjoner (m) og plankelengde
X_POS = np.array([0.025, 0.26, 0.64, 0.815, 0.965], dtype=float)
L_M   = 1.00
SMOOTH_N = 5

PAT = re.compile(r'(p0|p1|p2|p3|p4|r0|r1|r2|r3|r4)\s*:\s*(-?\d+(?:\.\d+)?)')

def parse(line:str):
    kv = dict(PAT.findall(line))
    if len(kv) < 10:  # krever full set
        return None
    p = np.array([float(kv[f"p{i}"]) for i in range(5)], dtype=float)
    r = np.array([float(kv[f"r{i}"]) for i in range(5)], dtype=float)
    return p, r

def integrate_shape(x, theta_deg):
    th = np.deg2rad(theta_deg)
    y = np.zeros_like(x)
    for i in range(1, len(x)):
        y[i] = y[i-1] + 0.5*(th[i]+th[i-1])*(x[i]-x[i-1])  # dy/dx ≈ theta
    # fjern lineær trend (forankre endene ~0)
    A = np.vstack([x, np.ones_like(x)]).T
    m, c = np.linalg.lstsq(A, y, rcond=None)[0]
    return y - (m*x + c)

# ---- Serial ----
ser = serial.Serial(PORT, BAUD, timeout=0)  # non-blocking
time.sleep(1.0)                             # Uno reset
ser.reset_input_buffer()

# ---- Plot-setup ----
fig, (axB, axT) = plt.subplots(1,2, figsize=(9,4))
axB.set_title("Bøy (mm)"); axB.set_xlim(0, L_M); axB.set_ylim(-20, 20)
axB.set_xlabel("x [m]"); axB.set_ylabel("mm")
axT.set_title("Torsjon (deg)"); axT.set_ylim(-10, 10)
axT.set_xlabel("segment"); axT.set_ylabel("deg")

lineB, = axB.plot(X_POS, np.zeros_like(X_POS), marker='o')
scatB = axB.scatter(X_POS, np.zeros_like(X_POS), s=25)
bars  = axT.bar([f"{i}-{i+1}" for i in range(4)], [0,0,0,0])

pbuf = [deque(maxlen=SMOOTH_N) for _ in range(5)]
rbuf = [deque(maxlen=SMOOTH_N) for _ in range(5)]

last_bad = None

def update(_frame):
    # keep references to artists for safe returns
    artists = (lineB, scatB, *bars)

    # static buffer across calls
    if not hasattr(update, "buf"):
        update.buf = ""

    # read everything currently available (low-latency)
    n = ser.in_waiting
    if n:
        try:
            chunk = ser.read(n).decode(errors="ignore")
            update.buf += chunk
        except Exception:
            return artists

    # find the last newline (works with \n or \r or \r\n)
    last_nl = max(update.buf.rfind("\n"), update.buf.rfind("\r"))
    if last_nl == -1:
        # no complete line yet
        return artists

    # take the last complete non-empty line
    head = update.buf[:last_nl]            # complete lines region
    update.buf = update.buf[last_nl+1:]    # keep tail for next time
    lines = [ln for ln in re.split(r'[\r\n]+', head) if ln.strip()]
    if not lines:
        return artists
    last = lines[-1]

    # parse that line
    parsed = parse(last)
    if parsed is None:
        return artists

    pitch, roll = parsed

    # smoothing
    for i in range(5):
        pbuf[i].append(pitch[i]); rbuf[i].append(roll[i])
    p = np.array([np.mean(b) for b in pbuf])
    r = np.array([np.mean(b) for b in rbuf])

    # bending
    y_mm = integrate_shape(X_POS, p) * 1000.0
    lineB.set_ydata(y_mm)
    scatB.set_offsets(np.c_[X_POS, y_mm])

    # torsion
    droll = np.diff(r)
    for k, b in enumerate(bars):
        b.set_height(droll[k])

    return artists

ani = FuncAnimation(fig, update, interval=40, blit=False)  # ~25 Hz
plt.show()

# rydd opp når vinduet lukkes
ser.close()
