import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import os
from ultralytics import YOLO
from rclpy.qos import qos_profile_sensor_data

class VisionTotal(Node):
    def __init__(self):
        super().__init__('vision_total_cuadrupedo')
        self.bridge = CvBridge()

        self.get_logger().info("Cargando modelo YOLOv8...")
        self.model = YOLO("yolov8n.pt") 
        self.get_logger().info("✅ Red neuronal y Profundidad activados.")

        # Memoria para guardar el último mapa de profundidad recibido
        self.depth_image = None
        
        # Audio del primer nodo
        self.audio_path = "/home/ieee/Enigma/miniqbot/Enigma_spot/src/media/wowwow.wav"
        self.audio_reproduciendo = False

        # 1. Suscripción a Profundidad (Alineada)
        self.sub_depth = self.create_subscription(
            Image,
            '/camera/camera/aligned_depth_to_color/image_raw',
            self.depth_callback,
            10)

        # 2. Suscripción a Color (Para YOLO)
        self.sub_color = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.color_callback,
            qos_profile_sensor_data)

    def depth_callback(self, msg):
        # Guardamos el mapa de profundidad en silencio en segundo plano
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception:
            pass

    def color_callback(self, msg):
        # Si aún no ha llegado el mapa de profundidad, ignoramos el frame de color
        if self.depth_image is None:
            return 

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            resultados = self.model(cv_image, verbose=False)
            
            distancia_minima_global = float('inf')
            objeto_mas_cercano = "Ninguno"

            # En lugar de usar la visualización automática de YOLO, 
            # dibujaremos nuestras propias cajas interactivas.
            for r in resultados:
                cajas = r.boxes
                for caja in cajas:
                    # Coordenadas de la caja
                    x1, y1, x2, y2 = map(int, caja.xyxy[0])
                    # Clase detectada
                    cls_id = int(caja.cls[0])
                    nombre_obj = self.model.names[cls_id]

                    # 1. Encontrar el centro exacto del objeto detectado
                    cx, cy = (x1 + x2) // 2, (y1 + y2) // 2

                    # 2. Tomar una muestra de 20x20 pixeles en el centro del objeto 
                    # usando nuestro mapa de profundidad
                    tamano = 10
                    roi_profundidad = self.depth_image[
                        max(0, cy - tamano) : min(self.depth_image.shape[0], cy + tamano),
                        max(0, cx - tamano) : min(self.depth_image.shape[1], cx + tamano)
                    ]

                    # 3. Filtrar ceros (ruido del sensor) y sacar la distancia real
                    profundidades_validas = roi_profundidad[roi_profundidad > 0]

                    if profundidades_validas.size > 0:
                        distancia_mm = np.min(profundidades_validas)
                        distancia_cm = distancia_mm / 10.0
                        
                        # Actualizar el registro del objeto más peligroso del frame
                        if distancia_mm < distancia_minima_global:
                            distancia_minima_global = distancia_mm
                            objeto_mas_cercano = nombre_obj

                        # --- SEMÁFORO DE DISTANCIA VISUAL ---
                        if distancia_mm < 400: # < 40 cm (CRÍTICO)
                            color = (0, 0, 255) # Rojo en BGR
                            texto = f"PELIGRO: {nombre_obj} a {distancia_cm:.1f}cm"
                        elif distancia_mm < 600: # 40 a 60 cm (PRECAUCIÓN)
                            color = (0, 255, 255) # Amarillo
                            texto = f"Cuidado: {nombre_obj} a {distancia_cm:.1f}cm"
                        else: # > 60 cm (SEGURO)
                            color = (0, 255, 0) # Verde
                            texto = f"{nombre_obj}: {distancia_cm:.1f}cm"

                        # Dibujar el rectángulo y el texto sobre la imagen
                        cv2.rectangle(cv_image, (x1, y1), (x2, y2), color, 2)
                        cv2.putText(cv_image, texto, (x1, max(20, y1 - 10)), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

            # --- LÓGICA DE AUDIO (Histéresis anti-tartamudeo) ---
            if distancia_minima_global < 400:
                # Mostrar alerta gigante en pantalla
                cv2.putText(cv_image, f"¡ALERTA! {objeto_mas_cercano.upper()} MUY CERCA", 
                            (50, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
                
                # Disparar audio una sola vez
                if not self.audio_reproduciendo:
                    self.get_logger().error(f"🚨 CRÍTICO: {objeto_mas_cercano} a {distancia_minima_global/10.0:.1f} cm")
                    os.system(f'paplay {self.audio_path} &')
                    self.audio_reproduciendo = True

            # Solo reiniciamos el audio si TODOS los objetos se alejaron a más de 45cm o no hay objetos
            elif distancia_minima_global > 450:
                self.audio_reproduciendo = False

            # Mostrar la ventana final
            cv2.imshow("Vision Total - Enigma Spot", cv_image)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error procesando frame conjunto: {e}")

def main(args=None):
    rclpy.init(args=args)
    nodo_vision = VisionTotal()
    try:
        rclpy.spin(nodo_vision)
    except KeyboardInterrupt:
        pass
    finally:
        nodo_vision.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
