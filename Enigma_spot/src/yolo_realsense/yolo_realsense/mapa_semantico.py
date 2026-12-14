import time
import json
import math
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge
from ultralytics import YOLO
import tf2_ros
import tf2_geometry_msgs


class MapaSemantico3D(Node):
    def __init__(self):
        super().__init__('mapa_semantico_3d')
        self.bridge = CvBridge()
        self.model = YOLO('yolov8n.pt')

        # Parámetros intrínsecos de la cámara (se llenan desde camera_info)
        self.fx = self.fy = self.cx = self.cy = None
        self.depth_img = None

        # Buffer y listener de TF2 (para pasar de cámara -> map y viceversa)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Categorías de permanencia
        self.CLASES_DINAMICAS = {'person', 'dog', 'cat'}
        self.CLASES_SEMIESTATICAS = {'chair', 'backpack', 'bottle', 'cup', 'laptop', 'suitcase'}
        self.CLASES_ESTATICAS = {'dining table', 'couch', 'bed', 'tv', 'refrigerator'}
        self.CLASES_INTERES = self.CLASES_DINAMICAS | self.CLASES_SEMIESTATICAS | self.CLASES_ESTATICAS

        # Memoria de objetos: id -> {clase, tipo, pos:[x,y,z], last_seen, missing_count}
        self.objetos = {}
        self.next_id = 1

        # Suscripciones a tus tópicos /camera/camera/...
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.info_cb, 10)
        self.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw', self.depth_cb, 10)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.rgb_cb, 10)

        # Publicador de marcadores 3D para RViz2
        self.marker_pub = self.create_publisher(MarkerArray, '/mapa_semantico/markers', 10)

        self.get_logger().info('Mapa Semántico 3D iniciado. Esperando cámara y TF map...')

    def info_cb(self, msg: CameraInfo):
        if self.fx is None:
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]

    def depth_cb(self, msg: Image):
        self.depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def clasificar_tipo(self, clase: str) -> str:
        if clase in self.CLASES_DINAMICAS:
            return 'dinamico'
        if clase in self.CLASES_SEMIESTATICAS:
            return 'semiestatico'
        return 'estatico'

    def rgb_cb(self, msg: Image):
        if self.fx is None or self.depth_img is None:
            return

        optical_frame = msg.header.frame_id
        try:
            # Transformaciones actuales entre la cámara óptica y el mapa global
            tf_cam_to_map = self.tf_buffer.lookup_transform('map', optical_frame, rclpy.time.Time())
            tf_map_to_cam = self.tf_buffer.lookup_transform(optical_frame, 'map', rclpy.time.Time())
        except Exception:
            return

        rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = self.depth_img.shape
        ahora = time.time()

        # 1. Detección con YOLO
        resultados = self.model(rgb, conf=0.45, verbose=False)[0]
        ids_vistos_este_frame = set()

        for box in resultados.boxes:
            cls_name = self.model.names[int(box.cls[0])]
            if cls_name not in self.CLASES_INTERES:
                continue

            x1, y1, x2, y2 = map(int, box.xyxy[0])
            u = int((x1 + x2) / 2)
            v = int((y1 + y2) / 2)

            # Mediana de profundidad en parche 10x10 alrededor del centro
            roi = self.depth_img[max(0, v - 5):min(h, v + 5), max(0, u - 5):min(w, u + 5)]
            validos = roi[(roi > 300) & (roi < 4500)]  # Entre 0.3 m y 4.5 m
            if validos.size == 0:
                continue

            z_cam = float(np.median(validos)) / 1000.0
            x_cam = (u - self.cx) * z_cam / self.fx
            y_cam = (v - self.cy) * z_cam / self.fy

            # Proyectar a coordenadas globales (map)
            pt_cam = PointStamped()
            pt_cam.header.frame_id = optical_frame
            pt_cam.point.x, pt_cam.point.y, pt_cam.point.z = x_cam, y_cam, z_cam
            pt_map = tf2_geometry_msgs.do_transform_point(pt_cam, tf_cam_to_map)
            pos_map = [pt_map.point.x, pt_map.point.y, pt_map.point.z]

            # Asociar con objeto existente (radio de 0.6 m) o crear uno nuevo
            obj_id = self.asociar_o_crear(cls_name, pos_map, ahora)
            ids_vistos_este_frame.add(obj_id)

            # Dibujar en ventana de monitoreo
            label = f'{cls_name} #{obj_id} ({z_cam:.2f}m)'
            cv2.rectangle(rgb, (x1, y1), (x2, y2), (0, 255, 0), 2)
            cv2.putText(rgb, label, (x1, max(20, y1 - 8)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # 2. Limpieza de objetos dinámicos y objetos movidos fuera de cámara
        self.actualizar_memoria(ids_vistos_este_frame, tf_map_to_cam, w, h, ahora)

        # 3. Publicar marcadores 3D en RViz2
        self.publicar_marcadores()

        cv2.imshow('Mapa Semantico 3D - YOLO + TF2', rgb)
        cv2.waitKey(1)

    def asociar_o_crear(self, clase, pos_map, ahora):
        mejor_id = None
        mejor_dist = 0.60  # Tolerancia de asociación en metros

        for obj_id, data in self.objetos.items():
            if data['clase'] != clase:
                continue
            d = math.dist(data['pos'], pos_map)
            if d < mejor_dist:
                mejor_dist = d
                mejor_id = obj_id

        if mejor_id is not None:
            # Filtro exponencial suave para estabilizar la posición 3D
            alpha = 0.3
            p_old = self.objetos[mejor_id]['pos']
            self.objetos[mejor_id]['pos'] = [
                p_old[i] * (1 - alpha) + pos_map[i] * alpha for i in range(3)
            ]
            self.objetos[mejor_id]['last_seen'] = ahora
            self.objetos[mejor_id]['missing_count'] = 0
            return mejor_id

        obj_id = self.next_id
        self.next_id += 1
        self.objetos[obj_id] = {
            'clase': clase,
            'tipo': self.clasificar_tipo(clase),
            'pos': pos_map,
            'last_seen': ahora,
            'missing_count': 0
        }
        self.get_logger().info(f'Nuevo objeto registrado: {clase} #{obj_id} en {[round(c, 2) for c in pos_map]}')
        return obj_id

    def actualizar_memoria(self, vistos, tf_map_to_cam, w, h, ahora):
        para_borrar = []

        for obj_id, data in self.objetos.items():
            if obj_id in vistos:
                continue

            # Regla A: Dinámicos (personas) caducan rápido aunque no se miren
            if data['tipo'] == 'dinamico':
                if (ahora - data['last_seen']) > 2.0:
                    para_borrar.append(obj_id)
                continue

            # Regla B: Semi-estáticos / Estáticos -> comprobar si deberían estar en cámara
            pt_map = PointStamped()
            pt_map.header.frame_id = 'map'
            pt_map.point.x, pt_map.point.y, pt_map.point.z = data['pos']
            pt_cam = tf2_geometry_msgs.do_transform_point(pt_map, tf_map_to_cam)

            zc = pt_cam.point.z
            if 0.5 < zc < 3.5:
                u = int((pt_cam.point.x * self.fx / zc) + self.cx)
                v = int((pt_cam.point.y * self.fy / zc) + self.cy)

                # ¿Cae dentro del campo de visión (con margen de bordes)?
                if 40 < u < (w - 40) and 40 < v < (h - 40):
                    depth_actual = float(self.depth_img[v, u]) / 1000.0

                    # Si hay algo más cerca tapando (oclusión), NO borrar
                    if 0.2 < depth_actual < (zc - 0.20):
                        continue

                    # Si vemos vacío o algo más atrás, el objeto ya no está ahí
                    data['missing_count'] += 1
                    limite = 10 if data['tipo'] == 'semiestatico' else 35
                    if data['missing_count'] >= limite:
                        self.get_logger().warning(f"Objeto movido/eliminado de memoria: {data['clase']} #{obj_id}")
                        para_borrar.append(obj_id)

        for obj_id in para_borrar:
            del self.objetos[obj_id]

    def publicar_marcadores(self):
        array = MarkerArray()

        # Limpiar marcadores previos para reflejar borrados al instante
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        colores = {
            'dinamico': (1.0, 0.2, 0.2),      # Rojo
            'semiestatico': (1.0, 0.8, 0.0),  # Amarillo
            'estatico': (0.2, 0.9, 0.3)       # Verde
        }

        for obj_id, data in self.objetos.items():
            r, g, b = colores[data['tipo']]

            # Esfera en la posición 3D del objeto
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'objetos_3d'
            m.id = obj_id * 2
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = data['pos']
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.85
            array.markers.append(m)

            # Etiqueta de texto encima de la esfera
            t = Marker()
            t.header.frame_id = 'map'
            t.header.stamp = m.header.stamp
            t.ns = 'etiquetas_3d'
            t.id = obj_id * 2 + 1
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = data['pos'][0]
            t.pose.position.y = data['pos'][1]
            t.pose.position.z = data['pos'][2] + 0.30
            t.scale.z = 0.18
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = f"{data['clase']} #{obj_id}"
            array.markers.append(t)

        self.marker_pub.publish(array)

    def guardar_json(self, ruta='/home/ieee/mapa_objetos.json'):
        # Guardamos solo la estructura fija y semi-estática (sin personas)
        fijos = {k: v for k, v in self.objetos.items() if v['tipo'] != 'dinamico'}
        with open(ruta, 'w') as f:
            json.dump(fijos, f, indent=2)
        self.get_logger().info(f'Mapa semántico guardado en {ruta} ({len(fijos)} objetos).')


def main(args=None):
    rclpy.init(args=args)
    nodo = MapaSemantico3D()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.guardar_json()
        nodo.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
