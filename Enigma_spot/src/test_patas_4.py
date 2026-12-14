import time
import math
from dynamixel_sdk import *

# --- CONFIGURACIÓN DYNAMIXEL AX-12A ---
PROTOCOL_VERSION = 1.0
BAUDRATE         = 1000000
DEVICENAME       = '/dev/ttyUSB0'

ADDR_AX_TORQUE_ENABLE = 24
ADDR_AX_GOAL_POSITION = 30  # 2 bytes (30, 31)
ADDR_AX_MOVING_SPEED  = 32  # 2 bytes (32, 33)

# Constante de conversión AX-12A: 1 unidad de velocidad ≈ 0.111 rpm ≈ 2.27 ticks/s
TICKS_POR_SEG_POR_UNIDAD_VEL = 2.27

# --- PROPORCIÓN DE ESLABONES SEGÚN EL MODELO 3D (mm) ---
# Puedes cambiarlos por tus medidas reales en mm; la relación L_AB/L_BC es adimensional
L_AB = 297.0  # Muslo (Fémur)
L_BC = 312.0  # Rodilla invertida (Tibia)

# --- POSICIONES CALIBRADAS (IDs 1 al 12) ---
REPOSO = {
    1:  838,  2: 818,  3: 818,   # Delantera derecha  (cadera, muslo, rodilla)
    4:  210,  5: 196,  6: 196,   # Delantera izquierda
    7:  771,  8: 834,  9: 815,   # Trasera derecha
    10: 206, 11: 205, 12: 200    # Trasera izquierda
}

DE_PIE = {
    1:  838,  2: 709,  3: 535,   # Delantera derecha
    4:  210,  5: 334,  6: 471,   # Delantera izquierda
    7:  771,  8: 712,  9: 557,   # Trasera derecha
    10: 206, 11: 315, 12: 483    # Trasera izquierda
}

CADERAS  = [1, 4, 7, 10]
MUSLOS   = [2, 5, 8, 11]
RODILLAS = [3, 6, 9, 12]
MOVILES  = MUSLOS + RODILLAS
TODOS    = list(range(1, 13))

# --- PARÁMETROS DE MOVIMIENTO ---
DURACION_SUBIDA = 1.5   # Segundos de Reposo -> De pie (baja este valor si lo quieres más rápido)
DURACION_BAJADA = 1.5   # Segundos de De pie -> Reposo
PASOS           = 45    # Resolución de la curva (45 pasos en 1.5 s ≈ 30 Hz fluidos)

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

# Escribe Goal Position (addr 30-31) + Moving Speed (addr 32-33) en un único paquete
sync_pos_vel = GroupSyncWrite(portHandler, packetHandler, ADDR_AX_GOAL_POSITION, 4)


def enviar_sync(posiciones_dict, velocidades_dict):
    """Envía posición y velocidad a todos los motores indicados en un solo paquete USB."""
    sync_pos_vel.clearParam()
    for m_id, pos in posiciones_dict.items():
        pos_int = int(max(0, min(1023, round(pos))))
        vel_int = int(max(1, min(1023, round(velocidades_dict[m_id]))))
        param = [
            DXL_LOBYTE(pos_int), DXL_HIBYTE(pos_int),
            DXL_LOBYTE(vel_int), DXL_HIBYTE(vel_int)
        ]
        sync_pos_vel.addParam(m_id, param)
    sync_pos_vel.txPacket()


def calcular_theta_B(theta_a):
    """Relación de alineación vertical X_C(t) = X_A: cos(theta_B) = (L_AB / L_BC) * cos(theta_A)."""
    arg = max(-1.0, min(1.0, (L_AB * math.cos(theta_a)) / L_BC))
    return math.acos(arg)


def postura_en_instante(u):
    """
    Calcula los 8 ángulos móviles para una fracción u en [0.0 (Reposo), 1.0 (De pie)],
    aplicando perfil S-curve suave y compensación no lineal de rodilla invertida.
    """
    # Perfil cosenoidal para acelerar y frenar suavemente sin golpes
    u_suave = 0.5 * (1.0 - math.cos(math.pi * u))

    # Curva trigonométrica de alineación vertical
    theta_A_rep = math.radians(65.0)
    theta_A_pie = math.radians(25.0)
    theta_B_rep = calcular_theta_B(theta_A_rep)
    theta_B_pie = calcular_theta_B(theta_A_pie)

    theta_A_t = theta_A_rep + u_suave * (theta_A_pie - theta_A_rep)
    theta_B_t = calcular_theta_B(theta_A_t)

    if abs(theta_B_pie - theta_B_rep) > 1e-5:
        s_rodilla = (theta_B_t - theta_B_rep) / (theta_B_pie - theta_B_rep)
    else:
        s_rodilla = u_suave

    pos = {}
    for m in MUSLOS:
        pos[m] = REPOSO[m] + u_suave * (DE_PIE[m] - REPOSO[m])
    for r in RODILLAS:
        pos[r] = REPOSO[r] + s_rodilla * (DE_PIE[r] - REPOSO[r])
    return pos


def ejecutar_transicion(subiendo=True, duracion_seg=1.5, pasos=45):
    """Mueve sincronizadamente las 4 patas de Reposo->De pie (subiendo=True) o viceversa."""
    dt = duracion_seg / pasos
    pos_anterior = postura_en_instante(0.0 if subiendo else 1.0)
    t_inicio = time.perf_counter()

    for i in range(1, pasos + 1):
        u = (i / pasos) if subiendo else (1.0 - i / pasos)
        pos_actual = postura_en_instante(u)

        # Velocidad instantánea individual por motor (absorbe K(t) y diferencias de recorrido)
        velocidades = {}
        for m_id in MOVILES:
            delta_ticks = abs(pos_actual[m_id] - pos_anterior[m_id])
            vel_necesaria = (delta_ticks / dt) / TICKS_POR_SEG_POR_UNIDAD_VEL
            # Margen del 25 % para seguir la trayectoria sin rezagarse ni pausarse
            velocidades[m_id] = max(40, min(1023, vel_necesaria * 1.25))

        enviar_sync(pos_actual, velocidades)
        pos_anterior = pos_actual

        # Espera compensando el tiempo exacto de ejecución del bucle
        t_objetivo = t_inicio + i * dt
        espera = t_objetivo - time.perf_counter()
        if espera > 0:
            time.sleep(espera)


def main():
    if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
        print("❌ Error de comunicación con /dev/ttyUSB0. Revisa conexión, permisos y Wizard.")
        return

    try:
        print("⚡ Activando torque en los 12 motores...")
        for m_id in TODOS:
            packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_AX_TORQUE_ENABLE, 1)

        print("🔒 Posicionando caderas fijas y acomodando en REPOSO inicial...")
        vel_acomodo = {m_id: 90 for m_id in TODOS}
        enviar_sync(REPOSO, vel_acomodo)
        time.sleep(2.5)

        print("⬆️ Subiendo a DE PIE (4 patas sincronizadas)...")
        ejecutar_transicion(subiendo=True, duracion_seg=DURACION_SUBIDA, pasos=PASOS)
        time.sleep(2.0)

        print("⬇️ Regresando a REPOSO...")
        ejecutar_transicion(subiendo=False, duracion_seg=DURACION_BAJADA, pasos=PASOS)
        time.sleep(1.5)

        print("✅ Ciclo Reposo -> De pie -> Reposo completado.")

    except KeyboardInterrupt:
        print("\n🛑 Prueba detenida manualmente.")

    finally:
        print("💤 Relajando todos los motores (Torque OFF)...")
        for m_id in TODOS:
            packetHandler.write1ByteTxRx(portHandler, m_id, ADDR_AX_TORQUE_ENABLE, 0)
        portHandler.closePort()


if __name__ == '__main__':
    main()
