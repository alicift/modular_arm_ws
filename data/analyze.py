import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

bag = sys.argv[1]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
            rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in reader.get_all_topics_and_types()}

js_t = []
cs_t, cs_err, cs_ref, cs_fb, names = [], [], [], [], None
while reader.has_next():
    topic, data, _ = reader.read_next()
    msg = deserialize_message(data, get_message(types[topic]))
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if topic == '/joint_states':
        js_t.append(t)
    else:
        names = list(msg.joint_names)
        cs_t.append(t)
        cs_err.append(list(msg.error.positions))
        cs_ref.append(list(msg.reference.positions))
        cs_fb.append(list(msg.feedback.positions))

js_t = np.array(js_t); cs_t = np.array(cs_t)
err = np.array(cs_err); ref = np.array(cs_ref); fb = np.array(cs_fb)

dt = np.diff(js_t)
dur = js_t[-1] - js_t[0]
print(f"joint_states: {len(js_t)} mesaj, {dur:.2f} s (sim), ort. hiz {len(js_t)/dur:.2f} Hz")
print(f"  dt min/max: {dt.min()*1e3:.1f}/{dt.max()*1e3:.1f} ms, 15 ms'den buyuk bosluk: {(dt > 0.015).sum()}")

moving = np.abs(np.gradient(ref, cs_t, axis=0)).max(axis=1) > 1e-4
settle = cs_t > (cs_t[moving][-1] + 1.0) if moving.any() else np.zeros_like(cs_t, bool)

print("\nEklem bazli sonuclar (rad):")
for i, n in enumerate(names):
    rmse = np.sqrt(np.mean(err[moving, i] ** 2)) if moving.any() else float('nan')
    ss = np.mean(np.abs(err[settle, i])) if settle.any() else float('nan')
    print(f"  {n:22s} RMSE(hareket)={rmse:.5f}  max|e|={np.abs(err[:, i]).max():.5f}  kalici hata={ss:.2e}")

fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
t0 = cs_t[0]
for i, n in enumerate(names):
    ax[0].plot(cs_t - t0, fb[:, i], label=n)
    ax[0].plot(cs_t - t0, ref[:, i], 'k:', lw=0.7)
    ax[1].plot(cs_t - t0, err[:, i], label=n)
ax[0].set_ylabel('Position [rad]'); ax[0].legend(fontsize=7); ax[0].grid(True)
ax[1].set_ylabel('Tracking error [rad]'); ax[1].set_xlabel('Simulation time [s]'); ax[1].grid(True)
plt.tight_layout(); plt.savefig('tracking_4dof.png', dpi=200)
print("\nGrafik: tracking_4dof.png")
