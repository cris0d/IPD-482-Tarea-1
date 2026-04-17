import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation
from scipy.integrate import odeint

# ==========================================
# 1. PARÁMETROS DIMENSIONALES (Ajustables)
# ==========================================
L0 = 0.65  # Distancia entre ejes del tractor (m)
L1 = 0.80  # Distancia del enganche al eje del trailer (m)
d0 = 0.15  # Offset del enganche respecto al eje trasero del tractor (m)
W0 = 0.60  # Ancho del tractor 
W1 = 0.60  # Ancho del trailer 

# ==========================================
# 2. MODELO CINEMÁTICO
# ==========================================
def modelo_ttwr(q, t, v, phi):
    """
    Sistema de ecuaciones diferenciales del Tractor-Trailer.
    q: Estado actual [x, y, theta0, theta1]
    """
    x, y, theta0, theta1 = q
    
    x_dot = v * np.cos(theta0)
    y_dot = v * np.sin(theta0)
    theta0_dot = (v / L0) * np.tan(phi)
    
    # Ecuación diferencial del trailer (con offset d0)
    theta1_dot = (v / L1) * np.sin(theta0 - theta1) - ((d0 * v) / (L1 * L0)) * np.tan(phi) * np.cos(theta0 - theta1)
    
    return [x_dot, y_dot, theta0_dot, theta1_dot]

# ==========================================
# 3. GENERACIÓN DE TRAYECTORIAS
# ==========================================
dt = 0.1
t_recta = np.arange(0, 5, dt)     # 5 segundos en recta
t_curva = np.arange(5, 25, dt)    # 20 segundos en curva

# Condiciones iniciales: [x, y, theta0, theta1]
# Iniciamos con el trailer ligeramente desalineado para ver cómo se corrige en la recta
q0 = [0.0, 0.0, 0.0, -0.5] 

# Simular Línea Recta (v = 1.0 m/s, phi = 0 rad)
v_recta = 1.0
phi_recta = 0.0
sol_recta = odeint(modelo_ttwr, q0, t_recta, args=(v_recta, phi_recta))

# Simular Circunferencia (v = 1.0 m/s, phi = 0.3 rad)
q0_curva = sol_recta[-1] # Continuamos desde donde quedó la recta
v_curva = 1.0
phi_curva = 0.3
sol_curva = odeint(modelo_ttwr, q0_curva, t_curva, args=(v_curva, phi_curva))

# Unir ambos resultados
t_total = np.concatenate((t_recta, t_curva))
sol_total = np.vstack((sol_recta, sol_curva))

# Extraer estados
x = sol_total[:, 0]
y = sol_total[:, 1]
theta0 = sol_total[:, 2]
theta1 = sol_total[:, 3]

# Calcular posición del enganche a lo largo del tiempo
xH = x - d0 * np.cos(theta0)
yH = y - d0 * np.sin(theta0)

# Calcular posición del eje del trailer a lo largo del tiempo
x_trailer = xH - L1 * np.cos(theta1)
y_trailer = yH - L1 * np.sin(theta1)

# ==========================================
# 4. CONFIGURACIÓN DE LA ANIMACIÓN
# ==========================================
fig, ax = plt.subplots(figsize=(10, 8))
ax.set_aspect('equal')
ax.grid(True, linestyle='--', alpha=0.6)
ax.set_title("Simulación Cinemática de Sistema Car-Like + 1-Trailer", fontsize=14)
ax.set_xlabel("X [m]")
ax.set_ylabel("Y [m]")

# Trazos de las huellas
linea_tractor, = ax.plot([], [], 'b--', label='Huella Eje Tractor', alpha=0.5)
linea_trailer, = ax.plot([], [], 'r--', label='Huella Eje Trailer', alpha=0.5)
ax.legend()

# Elementos del vehículo (geometrías para la animación)
chasis_tractor = patches.Rectangle((0, 0), L0 + d0 + 0.2, W0, fc='blue', alpha=0.4, ec='black')
chasis_trailer = patches.Rectangle((0, 0), L1 + 0.2, W1, fc='red', alpha=0.4, ec='black')
barra_enganche, = ax.plot([], [], 'k-', lw=2)

ax.add_patch(chasis_tractor)
ax.add_patch(chasis_trailer)

# Ajustar límites de la gráfica
ax.set_xlim(-2, np.max(x) + 5)
ax.set_ylim(-2, np.max(y) + 12)

def init():
    linea_tractor.set_data([], [])
    linea_trailer.set_data([], [])
    barra_enganche.set_data([], [])
    return linea_tractor, linea_trailer, chasis_tractor, chasis_trailer, barra_enganche

def animate(i):
    # Actualizar huellas históricas
    linea_tractor.set_data(x[:i], y[:i])
    linea_trailer.set_data(x_trailer[:i], y_trailer[:i])
    
    # Pose del Tractor
    # Transformación: Rotar respecto al eje trasero, luego trasladar a (x,y)
    t_trans = patches.transforms.Affine2D().rotate_around(0, 0, theta0[i]) + \
              patches.transforms.Affine2D().translate(x[i], y[i]) + ax.transData
    chasis_tractor.set_transform(t_trans)
    chasis_tractor.set_xy((-0.2, -W0/2)) 
    
    # Pose del Trailer
    tr_trans = patches.transforms.Affine2D().rotate_around(0, 0, theta1[i]) + \
               patches.transforms.Affine2D().translate(x_trailer[i], y_trailer[i]) + ax.transData
    chasis_trailer.set_transform(tr_trans)
    chasis_trailer.set_xy((-0.2, -W1/2))
    
    # Dibujar línea física del enganche (desde H hasta el eje del trailer)
    barra_enganche.set_data([xH[i], x_trailer[i]], [yH[i], y_trailer[i]])
    
    return linea_tractor, linea_trailer, chasis_tractor, chasis_trailer, barra_enganche

# Crear animación
ani = FuncAnimation(fig, animate, frames=len(t_total), init_func=init, blit=True, interval=dt*1000)
plt.show()