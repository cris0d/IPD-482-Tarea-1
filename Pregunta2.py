"""
Robot omnidireccional con 3 ruedas suecas
"""

import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.patches import Circle
from matplotlib.animation import FuncAnimation
from matplotlib.lines import Line2D

# =====================================================
#           PARÁMETROS DEL ROBOT
# =====================================================
R_robot = 0.2
r_rueda = 0.05

theta_r  = 0.0
theta_1  = theta_r
theta_2  = 120 * np.pi / 180
theta_3  = 240 * np.pi / 180

M_inv = (1 / r_rueda) * np.array([
    [-np.sin(theta_r),               np.cos(theta_r),               R_robot],
    [-np.sin(theta_r + theta_2),     np.cos(theta_r + theta_2),     R_robot],
    [-np.sin(theta_r + theta_3),     np.cos(theta_r + theta_3),     R_robot],
])

M_dir = (2 * r_rueda / 3) * np.array([
    [-np.sin(theta_1), -np.sin(theta_1 + theta_2), -np.sin(theta_1 + theta_3)],
    [ np.cos(theta_1),  np.cos(theta_1 + theta_2),  np.cos(theta_1 + theta_3)],
    [1/(2*R_robot),     1/(2*R_robot),              1/(2*R_robot)            ],
])

# =====================================================
#           PARÁMETROS DE LA TRAYECTORIA
# =====================================================
v_lineal        = 0.5
distancia_recta = 2.0
r_curva         = 0.5
w_curva         = v_lineal / r_curva
t_recta         = distancia_recta / v_lineal
t_curva         = (np.pi * r_curva) / v_lineal
t_final         = 2 * t_recta + 2 * t_curva
dt              = 0.01

# =====================================================
#           PRE-CÁLCULO DE LA SIMULACIÓN
# =====================================================
tiempos = np.arange(0, t_final + dt, dt)
N = len(tiempos)

poses = np.zeros((N, 3))
vxs   = np.zeros(N)
vys   = np.zeros(N)
vths  = np.zeros(N)

pose = np.array([0.0, 0.0, 0.0])

for i, t in enumerate(tiempos):
    vx = vy = v_theta = 0.0

    if t <= t_recta:
        vx, vy, v_theta = v_lineal, 0.0, 0.0
    elif t <= (t_recta + t_curva):
        theta_c = -np.pi/2 + w_curva * (t - t_recta)
        vx      = -r_curva * w_curva * np.sin(theta_c)
        vy      =  r_curva * w_curva * np.cos(theta_c)
        v_theta =  v_lineal / r_curva
    elif t <= (2*t_recta + t_curva):
        vx, vy, v_theta = -v_lineal, 0.0, 0.0
    else:
        theta_c = np.pi/2 - w_curva * (t - (2*t_recta + t_curva))
        vx      = -r_curva * w_curva * np.sin(theta_c)
        vy      =  r_curva * w_curva * np.cos(theta_c)
        v_theta = -v_lineal / r_curva

    vxs[i] = vx;  vys[i] = vy;  vths[i] = v_theta

    ori = pose[2]
    Rot = np.array([[ np.cos(ori),  np.sin(ori), 0],
                    [-np.sin(ori),  np.cos(ori), 0],
                    [ 0,            0,           1]])
    v_local  = Rot @ np.array([vx, vy, v_theta])
    w_i      = M_inv @ v_local
    v_robot  = M_dir @ w_i
    v_global = Rot.T @ v_robot

    pose = pose + dt * v_global
    poses[i] = pose

# Limite de velocidad angular 
vth_max    = np.max(np.abs(vths))
vth_margin = vth_max * 1.18

# =====================================================
#           FIGURA Y EJES (FONDO BLANCO)
# =====================================================
fig = plt.figure(figsize=(14, 7.5))
fig.patch.set_facecolor('white') # Fondo de la ventana

fig.suptitle('Robot Omnidireccional  —  3 Ruedas Suecas',
             color='black', fontsize=14, fontweight='bold')
fig.subplots_adjust(top=0.93, left=0.07, right=0.97, bottom=0.10,
                    hspace=0.58, wspace=0.35)

ax_traj = fig.add_subplot(1, 2, 1)
ax_vx   = fig.add_subplot(3, 2, 2)
ax_vy   = fig.add_subplot(3, 2, 4)
ax_vth  = fig.add_subplot(3, 2, 6)

# Colores para esquema claro
BG        = 'white'
GRID_COL  = '#e0e0e0'
SPINE_COL = '#333333'
TEXT_COL  = 'black'

for ax in [ax_traj, ax_vx, ax_vy, ax_vth]:
    ax.set_facecolor(BG)
    for spine in ax.spines.values():
        spine.set_edgecolor(SPINE_COL)
        spine.set_linewidth(0.8)
    ax.tick_params(colors=TEXT_COL, labelsize=8)
    ax.grid(True, color=GRID_COL, linewidth=0.6, linestyle='--', alpha=0.8)
    ax.title.set_color(TEXT_COL)
    ax.xaxis.label.set_color(TEXT_COL)
    ax.yaxis.label.set_color(TEXT_COL)

# Trayectoria
ax_traj.set_xlim(-1, 3)
ax_traj.set_ylim(-0.5, 2.5)
ax_traj.set_xlabel('X_G [m]')
ax_traj.set_ylabel('Y_G [m]')
ax_traj.set_title('Trayectoria del robot', fontsize=10)
ax_traj.set_aspect('equal')

# Velocidades
vlim = v_lineal + 0.3
for ax, titulo in [
    (ax_vx,  'Velocidad  Vx  [m/s]'),
    (ax_vy,  'Velocidad  Vy  [m/s]'),
    (ax_vth, 'Vel. Angular  ω  [rad/s]'),
]:
    ax.set_xlim(0, t_final)
    ax.set_title(titulo, fontsize=9)
    ax.set_xlabel('Tiempo [s]', fontsize=8)

ax_vx.set_ylim(-vlim, vlim)
ax_vy.set_ylim(-vlim, vlim)
ax_vth.set_ylim(-vth_margin, vth_margin)   

# =====================================================
#           MODELO VISUAL DEL ROBOT (mejorado)
# =====================================================
R_vis   = 0.13     # Radio cuerpo
R_inner = 0.065    # Anillo interior
L_rueda = 0.075    # Largo de la rueda
W_rueda = 0.018    # Ancho de la rueda
ang_ruedas = [theta_1, theta_1 + theta_2, theta_1 + theta_3]

COLORES_RUEDAS = ['#ff6b8a', '#50e3c2', '#ffb84d']
C_BODY   = '#e1e8f5' 
C_BORDE  = '#1a2640' # Borde oscuro
C_ANILLO = '#adc2eb'
C_DOT    = '#1a2640' # Punto central oscuro
C_ARROW  = '#d9534f' # Flecha roja 

# Cuerpo principal
robot_body = Circle((0, 0), R_vis,
                     facecolor=C_BODY, edgecolor=C_BORDE,
                     linewidth=2.2, zorder=5)
ax_traj.add_patch(robot_body)

# Anillo decorativo interior
robot_ring = Circle((0, 0), R_inner,
                     facecolor='none', edgecolor=C_ANILLO,
                     linewidth=1.2, linestyle='--', zorder=6)
ax_traj.add_patch(robot_ring)

# Punto central
robot_dot = Circle((0, 0), 0.013,
                    facecolor=C_DOT, edgecolor='none', zorder=8)
ax_traj.add_patch(robot_dot)

# Flecha de orientacion
robot_arrow, = ax_traj.plot([], [], color=C_ARROW,
                              linewidth=2.0, zorder=7,
                              solid_capstyle='round')
robot_arrowhead, = ax_traj.plot([], [], color=C_ARROW,
                                  linestyle='none', zorder=7, markersize=7)

# Brazos radiales (del centro a cada rueda)
robot_arms = [ax_traj.plot([], [], color='#2a4578',
                             linewidth=1.2, zorder=4)[0]
              for _ in range(3)]

# Ruedas como poligonos (rectangulos rotados)
hruedas_rect = []
for c in COLORES_RUEDAS:
    p = plt.Polygon([[0,0],[0,0],[0,0],[0,0]], closed=True,
                    facecolor=c, edgecolor='black', # Borde negro
                    linewidth=0.8, alpha=0.90, zorder=6)
    ax_traj.add_patch(p)
    hruedas_rect.append(p)

# Linea central de brillo en cada rueda
hruedas_line = [ax_traj.plot([], [], '-', color='white',
                               linewidth=0.9, alpha=0.55, zorder=7)[0]
                for _ in range(3)]


def rueda_corners(cx, cy, ang_rueda, L, W):
    """Esquinas del rectángulo de la rueda en coordenadas globales."""
    dir_tang = ang_rueda + np.pi/2   # direccion tangencial (eje largo de la rueda)
    ct, st = np.cos(dir_tang), np.sin(dir_tang)
    cr, sr = np.cos(ang_rueda), np.sin(ang_rueda)
    # eje largo: dir_tang ; eje corto: dir_tang-90 = ang_rueda
    corners = np.array([
        [cx + L*ct + W*cr,  cy + L*st + W*sr],
        [cx + L*ct - W*cr,  cy + L*st - W*sr],
        [cx - L*ct - W*cr,  cy - L*st - W*sr],
        [cx - L*ct + W*cr,  cy - L*st + W*sr],
    ])
    return corners

# =====================================================
#           LINEA DE TRAYECTORIA Y TEXTO
# =====================================================
line_traj, = ax_traj.plot([], [], color='#2a4578', linewidth=1.8, # Trayectoria azul oscuro
                            zorder=2, alpha=0.6)

txt_time = ax_traj.text(0.02, 0.96, 't = 0.00 s',
                          transform=ax_traj.transAxes,
                          color='black', fontsize=10, va='top',
                          fontfamily='monospace')
# Graficas de velocidad
line_vx,  = ax_vx.plot([], [],  color='#ff6b8a', linewidth=1.8)
line_vy,  = ax_vy.plot([], [],  color='#50e3c2', linewidth=1.8)
line_vth, = ax_vth.plot([], [], color='#ffb84d', linewidth=1.8)

# Leyenda
legend_elements = [Line2D([0], [0], color=c, linewidth=3, label=l)
                   for c, l in zip(COLORES_RUEDAS,
                                   ['Rueda 1 (0°)', 'Rueda 2 (120°)', 'Rueda 3 (240°)'])]
ax_traj.legend(handles=legend_elements, loc='upper right', fontsize=8,
                facecolor='white', edgecolor=SPINE_COL, labelcolor='black')
# =====================================================
#           FUNCION DE ANIMACION
# =====================================================
SKIP = 3

def update(frame):
    i = min(frame * SKIP, N - 1)

    # Trayectoria
    line_traj.set_data(poses[:i+1, 0], poses[:i+1, 1])

    # Pose
    px, py, ang = poses[i]

    # Cuerpo
    robot_body.center = (px, py)
    robot_ring.center = (px, py)
    robot_dot.center  = (px, py)

    # Flecha orientacion
    frac = 0.82
    fx = px + R_vis * frac * np.cos(ang)
    fy = py + R_vis * frac * np.sin(ang)
    robot_arrow.set_data([px, fx], [py, fy])
    robot_arrowhead.set_data([fx], [fy])
    robot_arrowhead.set_marker((3, 0, np.degrees(ang) - 90))

    # Brazos y ruedas
    for k in range(3):
        ang_rg = ang + ang_ruedas[k]
        cx = px + R_robot * np.cos(ang_rg)
        cy = py + R_robot * np.sin(ang_rg)

        robot_arms[k].set_data([px, cx], [py, cy])

        corners = rueda_corners(cx, cy, ang_rg, L_rueda, W_rueda)
        hruedas_rect[k].set_xy(corners)

        dir_tang = ang_rg + np.pi/2
        xr = [cx - L_rueda * np.cos(dir_tang), cx + L_rueda * np.cos(dir_tang)]
        yr = [cy - L_rueda * np.sin(dir_tang), cy + L_rueda * np.sin(dir_tang)]
        hruedas_line[k].set_data(xr, yr)

    txt_time.set_text(f't = {tiempos[i]:.2f} s')

    line_vx.set_data(tiempos[:i+1],  vxs[:i+1])
    line_vy.set_data(tiempos[:i+1],  vys[:i+1])
    line_vth.set_data(tiempos[:i+1], vths[:i+1])

    return ([line_traj, robot_body, robot_ring, robot_dot,
             robot_arrow, robot_arrowhead, txt_time,
             line_vx, line_vy, line_vth]
            + robot_arms + hruedas_rect + hruedas_line)


n_frames = N // SKIP + 1
ani = FuncAnimation(fig, update, frames=n_frames,
                    interval=dt * SKIP * 1000,
                    blit=True, repeat=False)

plt.show()
