import time
from collections import deque

import matplotlib.pyplot as plt
import serial

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=1)
ser.flush()

plt.ion()
fig, ax1 = plt.subplots(figsize=(12, 6))
ax2 = ax1.twinx()  # Second Y-axis for speed

ax1.set_ylabel("Angle (degrees)", color="b")
ax2.set_ylabel("Speed (steps/s)", color="g")
ax1.set_xlabel("Time (ms)")
plt.title("Antenna Rotator: Target vs Position vs Speed")

# ax1.set_ylim(0, 360)
# ax2.set_ylim(-10, 10)

max_len = 500
xs = deque(maxlen=max_len)
ys_target = deque(maxlen=max_len)  # target (deg)
ys_pos = deque(maxlen=max_len)  # position (deg)
ys_speed = deque(maxlen=max_len)  # speed (steps/s)

(line_target,) = ax1.plot([], [], "r-", label="Target", linewidth=2)
(line_pos,) = ax1.plot([], [], "b-", label="Position", linewidth=2)
(line_speed,) = ax2.plot([], [], "g--", label="Speed", linewidth=2)

ax1.legend(loc="upper left")
ax2.legend(loc="upper right")

ax1.grid(True, linestyle="--", alpha=0.7)

while True:
    try:
        data = ser.readline().decode("utf-8").strip()

        # (time_ms,target,pos,speed)
        if data.startswith("(") and data.endswith("),"):
            data = data[1:-2]  # skip parentheses
            parts = data.split(",")

            if len(parts) == 4:
                time_ms, target, pos, speed = map(float, parts)

                xs.append(time_ms)
                ys_target.append(target)
                ys_pos.append(pos)
                ys_speed.append(speed)

                line_target.set_data(xs, ys_target)
                line_pos.set_data(xs, ys_pos)
                line_speed.set_data(xs, ys_speed)

                ax1.relim()
                ax2.relim()
                ax1.autoscale_view()
                ax2.autoscale_view()

                fig.canvas.draw()
                fig.canvas.flush_events()
                time.sleep(0.01)

    except KeyboardInterrupt:
        break
    except Exception as e:
        print(f"Error: {e}")
        time.sleep(0.1)

ser.close()
