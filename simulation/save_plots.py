"""
Generate and save all PID simulation plots as PNG files.
Run this from the repo root:
    python simulation/save_plots.py
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
from scipy import signal
from scipy.integrate import odeint
import os

# ── Output directory ────────────────────────────────────────────────────────
OUT = os.path.join(os.path.dirname(__file__), "..", "images")
os.makedirs(OUT, exist_ok=True)

plt.style.use("seaborn-v0_8-darkgrid")
COLORS = {"output": "#F5A623", "ref": "#4A90D9", "uncontrolled": "#9B9B9B",
          "ctrl_sig": "#7B68EE", "error": "#E74C3C"}

# ─────────────────────────────────────────────────────────────────────────────
# PLOT 1 — Discrete PID step response (parallel form, 1st-order plant)
# ─────────────────────────────────────────────────────────────────────────────
dt      = 0.01
T_total = 5.0
n_steps = int(T_total / dt)
time    = np.linspace(0, T_total, n_steps)
ref     = np.ones(n_steps)

Kp, Ti, Td = 1.2, 1.0, 0.02
q0 = Kp * (1 + Td / Ti)
q1 = -Kp * (1 - 2 * Td / Ti)
q2 = Kp * (Td / Ti)

y, u, e = np.zeros(n_steps), np.zeros(n_steps), np.zeros(n_steps)
e_k1, e_k2, u_k1 = 0.0, 0.0, 0.0
tau = 0.5

for k in range(2, n_steps):
    e[k]  = ref[k] - y[k-1]
    u[k]  = q0 * e[k] + q1 * e_k1 + q2 * e_k2 + u_k1
    y[k]  = y[k-1] + (dt / tau) * (-y[k-1] + u[k])
    e_k2, e_k1, u_k1 = e_k1, e[k], u[k]

fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
axes[0].plot(time, y,   color=COLORS["output"],      lw=2,   label="System Output y(t)")
axes[0].plot(time, ref, color=COLORS["ref"],  lw=1.5, ls="--", label="Setpoint")
axes[0].set_ylabel("Normalised Output", fontsize=12)
axes[0].set_title("Discrete PID Controller — Step Response\n"
                  f"Kp={Kp}, Ti={Ti}, Td={Td}  |  Plant τ={tau} s", fontsize=13, fontweight="bold")
axes[0].legend(fontsize=11); axes[0].set_ylim(-0.05, 1.4)

axes[1].plot(time, e, color=COLORS["error"], lw=1.5, label="Error e(t)")
axes[1].axhline(0, color="k", lw=0.8, ls="--")
axes[1].set_ylabel("Error", fontsize=12)
axes[1].set_xlabel("Time (s)", fontsize=12)
axes[1].legend(fontsize=11)

plt.tight_layout()
plt.savefig(os.path.join(OUT, "pid_step_response_discrete.png"), dpi=150, bbox_inches="tight")
plt.close()
print("Saved: pid_step_response_discrete.png")


# ─────────────────────────────────────────────────────────────────────────────
# PLOT 2 — Discrete PID with 2nd-order thermal plant (identified TF)
# ─────────────────────────────────────────────────────────────────────────────
from collections import deque

dt2      = 0.01
T2       = 10.0
n2       = int(T2 / dt2)
time2    = np.linspace(0, T2, n2)
ref2     = np.ones(n2); ref2[:int(1.0/dt2)] = 0   # step at t=1 s

# Identified plant TF: 0.7725 / (0.008669 s^2 + 0.1862 s + 1)
k_p = 0.7725; c_ = 0.008669; zeta2 = 0.1862 / 2; omega_n2 = 1
sys_d = signal.cont2discrete(([k_p], [c_, 2*zeta2*omega_n2, omega_n2**2]), dt2, method="bilinear")
b2 = np.ravel(sys_d[0]) / sys_d[1][0]
a2 = np.ravel(sys_d[1]) / sys_d[1][0]
max_len = max(len(a2), len(b2))
b2 = np.pad(b2, (0, max_len - len(b2)))
a2 = np.pad(a2, (0, max_len - len(a2)))

Kp2, Ti2, Td2 = 1.242, 1/1.133, 0.02
q02 = Kp2*(1+Td2/Ti2); q12 = -Kp2*(1-2*Td2/Ti2); q22 = Kp2*(Td2/Ti2)

y2, u2, e2 = np.zeros(n2), np.zeros(n2), np.zeros(n2)
ek1, ek2, uk1 = 0.0, 0.0, 0.0
u_hist = deque([0.0]*max_len, maxlen=max_len)
y_hist = deque([0.0]*(max_len-1), maxlen=max_len-1)

for k in range(2, n2):
    e2[k]  = ref2[k] - y2[k-1]
    u2[k]  = q02*e2[k] + q12*ek1 + q22*ek2 + uk1
    u_hist.appendleft(u2[k])
    y_k = np.dot(b2, list(u_hist)) - np.dot(a2[1:], list(y_hist))
    y2[k] = y_k; y_hist.appendleft(y_k)
    ek2, ek1, uk1 = ek1, e2[k], u2[k]

# Compute metrics
step_start = int(1.0/dt2)
y_step = y2[step_start:]
try:
    overshoot = (np.max(y_step) - 1.0) * 100
    band = 0.02
    settled = np.where(np.abs(y_step - 1.0) <= band)[0]
    settle_idx = next(i for i in range(len(settled)-10) if all(settled[i:i+10] == np.arange(settled[i], settled[i]+10)))
    t_settle = settled[settle_idx] * dt2
except Exception:
    overshoot = float("nan"); t_settle = float("nan")

fig, ax = plt.subplots(figsize=(10, 5))
ax.plot(time2, y2,   color=COLORS["output"], lw=2, label="System Output y(t)")
ax.plot(time2, ref2, color=COLORS["ref"], lw=1.5, ls="--", label="Reference Step")
ax.axhline(1.02, color="green", lw=0.8, ls=":", alpha=0.6)
ax.axhline(0.98, color="green", lw=0.8, ls=":", alpha=0.6, label="±2% settling band")
ax.fill_between(time2, 0.98, 1.02, alpha=0.08, color="green")
ax.set_xlabel("Time (s)", fontsize=12)
ax.set_ylabel("Normalised Output", fontsize=12)
title = (f"PID Control — Identified 2nd-Order Thermal Plant\n"
         f"G(s) = 0.7725 / (0.0087s² + 0.1862s + 1)    "
         f"Overshoot ≈ {overshoot:.1f}%   Settling ≈ {t_settle:.2f} s")
ax.set_title(title, fontsize=12, fontweight="bold")
ax.legend(fontsize=11)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "pid_second_order_plant.png"), dpi=150, bbox_inches="tight")
plt.close()
print("Saved: pid_second_order_plant.png")


# ─────────────────────────────────────────────────────────────────────────────
# PLOT 3 — Heated-tank ODE: PID-controlled vs uncontrolled (best visual)
# ─────────────────────────────────────────────────────────────────────────────
time_g = 0; integral_g = 0; time_prev_g = -1e-6; e_prev_g = 0

def PID_ctrl(Kp_, Ki_, Kd_, setpt, meas):
    global time_g, integral_g, time_prev_g, e_prev_g
    offset = 320
    e_ = setpt - meas
    P_ = Kp_ * e_
    integral_g += Ki_ * e_ * (time_g - time_prev_g)
    D_ = Kd_ * (e_ - e_prev_g) / (time_g - time_prev_g)
    MV = offset + P_ + integral_g + D_
    e_prev_g = e_; time_prev_g = time_g
    return MV

def sys_tank(t, temp, Tq):
    epsilon, tau_, Tf, Q = 1, 4, 300, 2
    return 1/(tau_*(1+epsilon))*(Tf-temp) + Q/(1+epsilon)*(Tq-temp)

# Uncontrolled
tspan_unc = np.linspace(0, 25, 200)
sol_unc   = odeint(sys_tank, 300, tspan_unc, args=(320,), tfirst=True)

# PID controlled
n_ctrl = 400; delta_t = 0.1; setpoint_t = 310
Kp_t, Ki_t, Kd_t = 0.6, 0.2, 0.1
y0_t = 300; y_sol = [y0_t]; t_sol = [0]; q_sol = [320]; time_prev_g = 0; integral_g = 0

for i in range(1, n_ctrl):
    time_g = i * delta_t
    tsp = np.linspace((i-1)*delta_t, time_g, 10)
    Tq = (PID_ctrl(Kp_t, Ki_t, Kd_t, setpoint_t, y_sol[-1]),)
    yi = odeint(sys_tank, y_sol[-1], tsp, args=Tq, tfirst=True)
    t_sol.append(time_g); y_sol.append(yi[-1][0]); q_sol.append(Tq[0])

y_arr = np.array(y_sol)
band_2pct = setpoint_t * 0.02
try:
    settled_idx = next(i for i in range(len(y_arr)) if all(
        abs(y_arr[j] - setpoint_t) < band_2pct for j in range(i, min(i+20, len(y_arr)))))
    t_settle_ctrl = t_sol[settled_idx]
    ss_err = abs(y_arr[-1] - setpoint_t)
except StopIteration:
    t_settle_ctrl = float("nan"); ss_err = abs(y_arr[-1] - setpoint_t)

fig = plt.figure(figsize=(12, 8))
gs  = gridspec.GridSpec(2, 1, height_ratios=[2, 1], hspace=0.35)
ax1 = fig.add_subplot(gs[0])
ax2 = fig.add_subplot(gs[1])

ax1.plot(t_sol, y_sol, color=COLORS["output"], lw=2.5, label="PID-Controlled Temperature")
ax1.plot(tspan_unc, sol_unc, color=COLORS["uncontrolled"], lw=1.5, ls="--",
         alpha=0.8, label="Uncontrolled (open-loop)")
ax1.axhline(setpoint_t, color=COLORS["ref"], lw=1.5, ls="--", label=f"Setpoint ({setpoint_t} °C)")
ax1.axhline(setpoint_t + band_2pct, color="green", lw=0.8, ls=":", alpha=0.6)
ax1.axhline(setpoint_t - band_2pct, color="green", lw=0.8, ls=":", alpha=0.6)
ax1.fill_between(t_sol, setpoint_t-band_2pct, setpoint_t+band_2pct, alpha=0.08, color="green")
ax1.set_ylabel("Temperature (°C)", fontsize=12)
ax1.set_title(f"Closed-Loop Thermal Control — PID vs Uncontrolled\n"
              f"Kp={Kp_t}, Ki={Ki_t}, Kd={Kd_t}   |   "
              f"Settling ≈ {t_settle_ctrl:.1f} s   |   SS Error ≈ {ss_err:.2f} °C",
              fontsize=12, fontweight="bold")
ax1.legend(fontsize=11); ax1.set_ylim(295, 325)
ax1.annotate(f"Settles ≈ {t_settle_ctrl:.1f} s", xy=(t_settle_ctrl, setpoint_t),
             xytext=(t_settle_ctrl+2, setpoint_t+4),
             arrowprops=dict(arrowstyle="->", color="black"), fontsize=10)

ax2.plot(t_sol, q_sol, color=COLORS["ctrl_sig"], lw=2, label="Control Signal Tq (Heater Power)")
ax2.axhline(320, color="gray", lw=0.8, ls="--", alpha=0.7, label="Baseline (320)")
ax2.set_xlabel("Time (s)", fontsize=12)
ax2.set_ylabel("Manipulated Variable", fontsize=12)
ax2.legend(fontsize=10)

plt.savefig(os.path.join(OUT, "pid_heated_tank_controlled_vs_uncontrolled.png"),
            dpi=150, bbox_inches="tight")
plt.close()
print("Saved: pid_heated_tank_controlled_vs_uncontrolled.png")


# ─────────────────────────────────────────────────────────────────────────────
# PLOT 4 — PID gain sensitivity: effect of varying Kp on step response
# ─────────────────────────────────────────────────────────────────────────────
dt3 = 0.01; T3 = 8.0; n3 = int(T3/dt3)
time3 = np.linspace(0, T3, n3)
ref3  = np.ones(n3)
tau3  = 0.5

kp_vals = [0.4, 0.8, 1.2, 2.0]
colors_kp = ["#3498DB", "#F5A623", "#2ECC71", "#E74C3C"]

fig, ax = plt.subplots(figsize=(10, 5))
for kp_v, col in zip(kp_vals, colors_kp):
    yy = np.zeros(n3); uu = np.zeros(n3); ee = np.zeros(n3)
    ek1_, ek2_, uk1_ = 0., 0., 0.
    q0_ = kp_v*(1+0.02/1.0); q1_ = -kp_v*(1-2*0.02/1.0); q2_ = kp_v*(0.02/1.0)
    for k in range(2, n3):
        ee[k] = ref3[k] - yy[k-1]
        uu[k] = q0_*ee[k] + q1_*ek1_ + q2_*ek2_ + uk1_
        yy[k] = yy[k-1] + (dt3/tau3)*(-yy[k-1] + uu[k])
        ek2_, ek1_, uk1_ = ek1_, ee[k], uu[k]
    ax.plot(time3, yy, color=col, lw=2, label=f"Kp = {kp_v}")

ax.plot(time3, ref3, color="black", lw=1.2, ls="--", label="Setpoint")
ax.set_xlabel("Time (s)", fontsize=12)
ax.set_ylabel("Normalised Output", fontsize=12)
ax.set_title("Effect of Proportional Gain (Kp) on PID Step Response\n"
             "Ki=0.20, Kd=0.001, Plant τ=0.5 s", fontsize=12, fontweight="bold")
ax.legend(fontsize=11); ax.set_ylim(-0.05, 1.6)
plt.tight_layout()
plt.savefig(os.path.join(OUT, "pid_kp_sensitivity.png"), dpi=150, bbox_inches="tight")
plt.close()
print("Saved: pid_kp_sensitivity.png")

print("\nAll plots saved to images/ folder.")
