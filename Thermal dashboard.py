import serial
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, Button
import time

# --- CONFIGURATION ---
SERIAL_PORT = 'COM4' 
BAUD_RATE = 115200

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
    time.sleep(2)
    ser.reset_input_buffer()
    print(f"✅ Unified Dashboard Online on {SERIAL_PORT}")
except Exception as e:
    print(f"❌ Error: {e}"); exit()

plt.ion()
fig = plt.figure(figsize=(14, 8), facecolor='#050505') 
fig.canvas.manager.set_window_title('C4ISR Thermal Command Center')
grid = np.full((8, 8), 25.0)

# THERMAL DISPLAY
ax_t = plt.axes([0.05, 0.4, 0.4, 0.5])
img = ax_t.imshow(grid, cmap='inferno', vmin=20, vmax=35, interpolation='bicubic')
ax_t.set_title("THERMAL CENTROID TRACKING", color='green', fontweight='bold'); ax_t.axis('off')

crosshair, = ax_t.plot([], [], 'c+', markersize=25, markeredgewidth=2)
target_box, = ax_t.plot([], [], 'c-', linewidth=2) 

# RADAR DISPLAY
ax_r = plt.axes([0.55, 0.4, 0.4, 0.5], facecolor='#0A0A0A')
ax_r.set_title("KINEMATIC GYRO RADAR", color='green', fontweight='bold')
ax_r.set_xlim(-90, 90); ax_r.set_ylim(-90, 90); ax_r.grid(True, color='green', alpha=0.2)
g_dot, = ax_r.plot([], [], 'go', markersize=10); m_dot, = ax_r.plot([], [], 'wo', markersize=8, alpha=0.5)

# ✅ VISUAL 15-DEGREE DEADZONE BOX
ax_r.plot([-15, 15, 15, -15, -15], [-15, -15, 15, 15, -15], 'r-', linewidth=2, alpha=0.6, label="15° Deadzone")
ax_r.legend(loc='upper right', facecolor='black', labelcolor='white')

txt = fig.text(0.5, 0.95, 'WAITING...', color='green', fontsize=12, ha='center', bbox=dict(facecolor='black', edgecolor='green'))
dir_txt = fig.text(0.75, 0.35, 'GYRO CMD: CENTERED', color='yellow', fontsize=14, fontweight='bold', ha='center', bbox=dict(facecolor='black'))

# SLIDERS
ax_min = plt.axes([0.05, 0.22, 0.3, 0.04], facecolor='#222222')
ax_max = plt.axes([0.05, 0.12, 0.3, 0.04], facecolor='#222222')
s_min = Slider(ax_min, 'Min °C', 15, 30, valinit=20, color='green')
s_max = Slider(ax_max, 'Max °C', 25, 45, valinit=35, color='green')
s_min.label.set_color('white'); s_max.label.set_color('white')
s_min.valtext.set_color('white'); s_max.valtext.set_color('white')

# SAFE COMMAND FUNCTION (Prevents Matplotlib crashing)
def cmd(m, p=0, t=0): 
    try:
        ser.write(f"{m},{p},{t}\n".encode())
    except:
        pass

# BUTTONS
ax_l = plt.axes([0.40, 0.15, 0.06, 0.08]); btn_l = Button(ax_l, 'LEFT', color='#111111', hovercolor='green')
ax_r_b = plt.axes([0.47, 0.15, 0.06, 0.08]); btn_r = Button(ax_r_b, 'RIGHT', color='#111111', hovercolor='green')
ax_u = plt.axes([0.54, 0.15, 0.06, 0.08]); btn_u = Button(ax_u, 'UP', color='#111111', hovercolor='green')
ax_d = plt.axes([0.61, 0.15, 0.06, 0.08]); btn_d = Button(ax_d, 'DOWN', color='#111111', hovercolor='green')

btn_auto = Button(plt.axes([0.7, 0.2, 0.12, 0.05]), 'AUTO TRACK', color='#004444', hovercolor='cyan')
btn_gyro = Button(plt.axes([0.7, 0.1, 0.12, 0.05]), 'GYRO ON', color='darkgreen', hovercolor='green')
btn_stop = Button(plt.axes([0.85, 0.15, 0.1, 0.1]), 'STOP', color='darkred', hovercolor='red')

# UPDATED SWEEP LIMITS (170 Pan, 120 Tilt)
btn_l.on_clicked(lambda e: cmd(1, 15, 90)); btn_r.on_clicked(lambda e: cmd(1, 170, 90))
btn_u.on_clicked(lambda e: cmd(1, 90, 15)); btn_d.on_clicked(lambda e: cmd(1, 90, 120))

btn_auto.on_clicked(lambda e: cmd(4)); btn_gyro.on_clicked(lambda e: cmd(2)); btn_stop.on_clicked(lambda e: cmd(0))

for b in [btn_l, btn_r, btn_u, btn_d, btn_auto, btn_gyro, btn_stop]: b.label.set_color('white')

plt.show(block=False)
plt.pause(0.1)

while True:
    try:
        # 1. Update Sliders
        if s_min.val >= s_max.val: s_max.set_val(s_min.val + 1)
        img.set_clim(vmin=s_min.val, vmax=s_max.val)
        
        # 2. Read Telemetry
        if ser.in_waiting > 600: ser.reset_input_buffer()
        if ser.in_waiting > 0:
            data = ser.readline().decode('utf-8', errors='ignore').strip().split(',')
            if len(data) == 73:
                grid = (np.reshape(np.array([float(x) for x in data[:64]]), (8, 8)) * 0.4) + (grid * 0.6)
                img.set_data(np.flip(grid))
                
                dist, locked = int(data[64]), int(data[65])
                cx, cy = float(data[66]), float(data[67])
                p, t = float(data[68]), float(data[69])
                gp, gr = float(data[70]), float(data[71])
                mode = int(data[72])
                
                # Draw Thermal Target Box
                if locked == 1: 
                    target_x = 7 - cx
                    target_y = 7 - cy
                    crosshair.set_data([target_x], [target_y])
                    target_box.set_data([target_x-0.8, target_x+0.8, target_x+0.8, target_x-0.8, target_x-0.8], 
                                        [target_y-0.8, target_y-0.8, target_y+0.8, target_y+0.8, target_y-0.8])
                else: 
                    crosshair.set_data([None], [None])
                    target_box.set_data([None], [None])
                
                m_str = ["STOPPED", "MANUAL", "CENTERING", "GYRO", "AUTO TRACK", "VISION"][mode]
                txt.set_text(f"MODE: {m_str} | RANGE: {dist}cm | SERVOS: {int(p)}/{int(t)}")
                
                # ✅ HUD LOGIC TRIGGERED AT 15 DEGREES
                if mode == 3: 
                    if abs(gr) > 15 and abs(gr) > abs(gp):
                        d_str = "RIGHT" if gr > 0 else "LEFT"
                    elif abs(gp) > 15 and abs(gp) > abs(gr):
                        d_str = "DOWN" if gp > 0 else "UP"
                    else:
                        d_str = "CENTERED (IN DEADZONE)"
                else:
                    d_str = "OFF"
                dir_txt.set_text(f"GYRO CMD: {d_str}")

                g_dot.set_data([gr], [gp]); m_dot.set_data([p-90], [t-90])
                fig.canvas.draw_idle()
        plt.pause(0.01)
    except Exception: 
        pass