# 3d-interceptor-guidance-simulation-An-Application-of-Projectile-Motion
This repository presents a physics-based 3D pursuit–evasion simulation implemented in Python. It models a high-speed interceptor engaging an evasive airborne target using classical mechanics, guidance theory, numerical integration, and scientific visualization.

🧠 Methodology
1. State Vector

The system state includes:

Interceptor position r_i, velocity v_i, mass m_i

Target position r_t, velocity v_t

y = [ r_i , v_i , m_i , r_t , v_t ]

2. Guidance Law (Augmented Proportional Navigation)

Relative geometry:

r_rel = r_t - r_i
v_rel = v_t - v_i


Line-of-sight (LOS) angular rate:

omega_LOS = (r_rel x v_rel) / |r_rel|^2


Guidance acceleration:

a_guidance = N (omega_LOS x v_i) + (N/2) a_t


A maximum G-limit is enforced to maintain physical realism.

3. Propulsion and Mass Burn

Thrust acceleration:

a_thrust = T / m_i


Mass depletion:

dm/dt = - (m0 - mf) / t_burn


Thrust is aligned with velocity during boost

After burnout, the interceptor enters a coast phase

4. Equations of Motion

Interceptor dynamics:

dr_i/dt = v_i
dv_i/dt = a_thrust + a_guidance - g * z_hat


Target dynamics:

dv_t/dt = a_t

5. Intercept Event Detection

Integration terminates when:

|r_t - r_i| <= R_kill


All post-intercept data is hard-clipped to avoid nonphysical artifacts.

🎥 Visualization

3D trajectory traces

Moving markers for interceptor and target

Freeze-frame intercept visualization

MP4 export using FFMpegWriter

📌 Applications

Guidance and control education

Computational physics

Autonomous pursuit modeling

Hybrid physics–AI research

🚀 How to Run
pip install numpy scipy matplotlib
python simulation.py

⚠️ Disclaimer

This repository is intended strictly for educational and scientific demonstration purposes.

