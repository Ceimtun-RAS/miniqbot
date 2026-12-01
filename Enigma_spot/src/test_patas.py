import time
from dynamixel_sdk import *

# Configuración base de Dynamixel
PROTOCOL_VERSION = 1.0
BAUDRATE         = 1000000
DEVICENAME       = '/dev/ttyUSB0'

# Direcciones de control AX-12A
ADDR_AX_TORQUE_ENABLE   = 24
ADDR_AX_GOAL_POSITION   = 30
ADDR_AX_MOVING_SPEED    = 32

# --- MOTORES FIJOS (Caderas 7 y 10) ---
# Se configuran con sus valores de posición fijos para la prueba con peso.
# Ajusta los valores de "posicion" si deseas que queden en un punto específico.
MOTORES_FIJOS = {
    7:  {"posicion": 771},  # Límite ajustado para que no quede torcido
    10: {"posicion": 823}   # Límite para el motor 10
}

# --- MOTORES DE MOVIMIENTO (Patas 1 y 2) ---
# Definición de las articulaciones y sus posiciones
# Para la pata simétrica aplicamos la fórmula: 1023 - posición_original
MOTORES = {
    # --- PATA 1 ---
    8:  {"inicio": 832, "fin": 520},
    9:  {"inicio": 814, "fin": 379},
    
    # --- PATA 2 (Simétrica) ---
    11: {"inicio": 1023 - 832, "fin": 1023 - 520}, # Resulta en: 191 -> 503
    12: {"inicio": 1023 - 814, "fin": 1023 - 379}  # Resulta en: 209 -> 644
}

portHandler = PortHandler(DEVICENAME)
packetHandler = PacketHandler(PROTOCOL_VERSION)

def main():
    if not portHandler.openPort() or not portHandler.setBaudRate(BAUDRATE):
        print("❌ Error de comunicación. Verifica el U2D2 y permisos.")
        return

    try:
        print("⚡ Activando torque y configurando velocidad síncrona...")
        for motor_id in MOTORES.keys():
            packetHandler.write1ByteTxRx(portHandler, motor_id, ADDR_AX_TORQUE_ENABLE, 1)
            # Velocidad suave para todo el grupo
            packetHandler.write2ByteTxRx(portHandler, motor_id, ADDR_AX_MOVING_SPEED, 100)
            
        print("\n🔄 Moviendo ambas patas a posición de INICIO...")
        # Al enviarlo en un ciclo rápido a 1Mbps, el movimiento es virtualmente simultáneo
        for motor_id, posiciones in MOTORES.items():
            packetHandler.write2ByteTxRx(portHandler, motor_id, ADDR_AX_GOAL_POSITION, posiciones["inicio"])
        
        time.sleep(2) 
        
        print("\n➡️ Ejecutando IDA sincronizada...")
        for motor_id, posiciones in MOTORES.items():
            packetHandler.write2ByteTxRx(portHandler, motor_id, ADDR_AX_GOAL_POSITION, posiciones["fin"])
        
        time.sleep(2.5)

        print("\n⬅️ Ejecutando VENIDA sincronizada...")
        for motor_id, posiciones in MOTORES.items():
            packetHandler.write2ByteTxRx(portHandler, motor_id, ADDR_AX_GOAL_POSITION, posiciones["inicio"])
        
        time.sleep(2.5)
        print("\n✅ Recorrido de ambas patas completado.")

    except KeyboardInterrupt:
        print("\n🛑 Prueba detenida manualmente.")

    finally:
        print("💤 Relajando motores (Torque OFF)...")
        for motor_id in MOTORES.keys():
            packetHandler.write1ByteTxRx(portHandler, motor_id, ADDR_AX_TORQUE_ENABLE, 0)
        portHandler.closePort()

if __name__ == '__main__':
    main()
