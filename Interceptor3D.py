import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
from matplotlib.animation import FuncAnimation, FFMpegWriter

# --- 1. SETTINGS & PHYSICS ---
G = 9.81
THRUST_I = 200000.0  # Massive thrust for Mach 5+ speed
M0_I, MF_I = 1200.0, 400.0
N_PN = 6.0           # Aggressive Lead Pursuit gain
KILL_ZONE = 20.0     # Trigger "Blast" when within 20 meters

def combat_dynamics(t, y):
    y = np.asarray(y)
    pos_i, vel_i, mi = y[0:3], y[3:6], y[6]
    pos_t, vel_t = y[7:10], y[10:13]
    
    vi_mag = np.linalg.norm(vel_i)
    rel_pos = pos_t - pos_i
    rel_vel = vel_t - vel_i
    dist = np.linalg.norm(rel_pos)
    
    # Target: Mach 2 evasive maneuver
    acc_t = np.array([0, 40 * np.sin(0.4 * t), -G])

    # GUIDANCE: Augmented Proportional Navigation
    acc_guidance = np.zeros(3)
    if dist > 1.0 and vi_mag > 10:
        omega_los = np.cross(rel_pos, rel_vel) / (dist**2)
        # N * (Omega x V_missile) + target acceleration compensation
        acc_guidance = N_PN * np.cross(omega_los, vel_i) + (0.5 * N_PN * acc_t)
        
        # Limit G-load to 50G
        mag = np.linalg.norm(acc_guidance)
        if mag > 50*G: acc_guidance *= (50*G / mag)

    # Thrust and Mass
    thrust_vec = (vel_i / vi_mag * THRUST_I) if vi_mag > 1 else np.array([0,0,THRUST_I])
    mdot = -(M0_I - MF_I) / 8.0 if t < 8.0 and mi > MF_I else 0

    acc_i = (thrust_vec / mi) + np.array([0, 0, -G]) + acc_guidance
    return np.concatenate([vel_i, acc_i, [mdot], vel_t, acc_t])

# Hit Detector: Terminates the solver
def hit_detector(t, y):
    y = np.asarray(y)
    dist = np.linalg.norm(y[7:10] - y[0:3])
    return dist - KILL_ZONE
hit_detector.terminal = True

# --- 2. SOLVE & DATA CLIP ---
# Target is far away (15km) and high (7km)
y0 = np.array([0,0,0, 0,0,100, M0_I, -15000, 1000, 7000, 850, -50, -100])

sol = solve_ivp(combat_dynamics, (0, 30), y0, 
                t_eval=np.linspace(0, 30, 1200), 
                events=hit_detector, method='RK45')

# --- HARD DATA CLIPPING ---
# We find the exact point where distance was minimum and DELETE everything after it
distances = np.linalg.norm(sol.y[7:10] - sol.y[0:3], axis=0)
hit_idx = np.argmin(distances)

# We prune the arrays so no "post-collision" data exists
clipped_y = sol.y[:, :hit_idx+1]
clipped_t = sol.t[:hit_idx+1]

print(f"Intercept confirmed at {clipped_t[-1]:.2f}s | Miss Distance: {distances[hit_idx]:.2f}m")

# --- 3. ANIMATION ---
fig = plt.figure(figsize=(10, 7), facecolor='black')
ax = fig.add_subplot(111, projection='3d')
ax.set_facecolor('black')
ax.set_xlim(-16000, 1000); ax.set_ylim(-1000, 2000); ax.set_zlim(0, 8000)

line_i, = ax.plot([], [], [], color='#00d4ff', lw=2, label='Interceptor')
line_t, = ax.plot([], [], [], color='#ff3333', lw=1.5, ls='--', label='Enemy Target')
pt_i = ax.scatter([], [], [], color='#00d4ff', s=50)
pt_t = ax.scatter([], [], [], color='#ff3333', s=50)
blast = ax.scatter([], [], [], color='yellow', s=1200, marker='*', alpha=0)

# 60 extra frames of "Freeze" to show the explosion
total_frames = len(clipped_t) + 60

def update(i):
    if i < len(clipped_t):
        # Normal Flight: Moving towards each other
        line_i.set_data(clipped_y[0, :i], clipped_y[1, :i])
        line_i.set_3d_properties(clipped_y[2, :i])
        line_t.set_data(clipped_y[7, :i], clipped_y[8, :i])
        line_t.set_3d_properties(clipped_y[9, :i])
        
        pt_i._offsets3d = (clipped_y[0:1, i], clipped_y[1:2, i], clipped_y[2:3, i])
        pt_t._offsets3d = (clipped_y[7:8, i], clipped_y[8:9, i], clipped_y[9:10, i])
        ax.set_title(f"Range: {distances[i]:.1f}m", color='white')
    else:
        # THE BLAST: Position is locked to the last known hit coordinate
        blast._offsets3d = (clipped_y[7:8, -1], clipped_y[8:9, -1], clipped_y[9:10, -1])
        blast.set_alpha(1.0)
        pt_i.set_alpha(0) # Hide missiles
        pt_t.set_alpha(0)
        ax.set_title("KINETIC DESTRUCTION SUCCESSFUL", color='yellow', fontweight='bold')
    
    return line_i, line_t, blast

ani = FuncAnimation(fig, update, frames=total_frames, interval=25, repeat=False)
plt.legend(labelcolor='white')

print("Final Export: 'iron_dome_kill.mp4'")
ani.save("iron_dome_kill.mp4", writer=FFMpegWriter(fps=30))
plt.show()
