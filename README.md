<div align="center">

# MiniQ-bot · Proyecto ENIGMA

### Prototipo de robot cuadrúpedo autónomo con servomotores Dynamixel AX-12A, ROS 2 y percepción 3D

<p>
  <img alt="Ceimtun-RAS" src="https://img.shields.io/badge/Ceimtun--RAS-Robótica-2c3e50">
  <img alt="ROS 2" src="https://img.shields.io/badge/ROS%202-Lyrical-22314E?logo=ros">
  <img alt="C++" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white">
  <img alt="Python" src="https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white">
  <img alt="Licencia" src="https://img.shields.io/badge/Licencia-ver%20LICENSE-blue">
  <img alt="Estado" src="https://img.shields.io/badge/Estado-En%20desarrollo-f39c12">
</p>

</div>

<div align="justify">

## 👥 Integrantes

| Integrante | Rol en el proyecto | GitHub |
|---|---|---|
| Daniel Alejandro Torres Sanabria | Coordinador actual · Diseño mecánico 3D | [@DanielTorresS](https://github.com/DanielTorresS) |
| Miguel Parra | Simulaciones y modelo URDF | [@miguetronic](https://github.com/miguetronic) |
| Frank | Programa de visión por cámara | [@Frank1456](https://github.com/Frank1456) |
| Yoseth | Programa de visión por cámara | [@usuario](https://github.com/) |
| Juan Esteban | Cálculos dinámicos y cinematica | [@usuario](https://github.com/) |
| Valentina Hernandez | Fundadora del proyecto | [@usuario](https://github.com/) |

## 🎯 Descripción

ENIGMA busca construir un **robot cuadrúpedo autónomo** capaz de desplazarse sobre terrenos regulares e irregulares. El robot combina:

- **Locomoción:** cuatro patas con 3 grados de libertad cada una, accionadas por servos Dynamixel AX-12A.
- **Control:** nodos de ROS 2 para leer y comandar los motores, con monitoreo de temperatura, voltaje y estado.
- **Percepción:** cámara Intel RealSense para reconocer objetos y generar nubes de puntos del entorno, y mapeo semántico 3D con RTAB-Map y YOLO.
- **Diseño:** modelo CAD en Autodesk Fusion exportado automáticamente a URDF para simulación en RViz.

### Objetivos

- Construir un prototipo funcional capaz de ejecutar **al menos dos rutinas de movimiento** en distintos entornos.
- Cumplir los requisitos de diseño: carga mínima de **2 kg** (peso propio), 3 GDL por pata, estructura resistente a impactos y reacción de movimiento menor a **3 s**.
- Integrar control, simulación y visión en un flujo reproducible por todo el equipo.

## ✨ Características

- 🦿 Modelo URDF con **13 eslabones y 12 articulaciones**, generado desde el CAD con un pipeline reproducible.
- 🔌 Driver de Dynamixel AX-12A en C++ con nodos ROS 2 independientes, configuración en YAML y launch file.
- 📊 Monitor de terminal y diagnósticos de motores (temperatura, voltaje, modo y estado).
- 🧪 Pruebas unitarias de la lógica pura (7 pruebas).
- 👁️ Detección de obstáculos con cámara y mapeo semántico 3D.
- 🤖 Rutinas básicas: **levantarse y acostarse**.

## 🧰 Hardware y software

| Categoría | Componentes |
|---|---|
| Actuadores | 14 × Dynamixel AX-12A, 2 × U2D2 y 1 × U2D2 PHB, 3 × GM6020 |
| Cómputo | Raspberry Pi 4 (8 GB), Jetson Nano |
| Percepción | Cámara Intel RealSense, sensor LiDAR 360° |
| Energía | Fuentes para motores, batería LiPo 12 V 1800 mAh |
| Fabricación | PETG negro, PLA gris, impresión 3D |
| Software | ROS 2 Lyrical (antes Humble), RViz, RTAB-Map, YOLO, Fusion, Dynamixel Wizard, MATLAB |

## 📁 Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| [`src/dynamixel_control_cpp/`](src/dynamixel_control_cpp/) | Driver, monitor, nodos demo y de prueba de carga para AX-12A |
| [`src/miniqbot_description/`](src/miniqbot_description/) | Descripción del robot (URDF, meshes y launch para RViz) |
| [`tools/fusion_to_urdf/`](tools/fusion_to_urdf/) | Exportación automática del CAD de Fusion a URDF |
| [`camera/`](camera/) | Detección de obstáculos con cámara y sonido |
| [`Enigma_spot/`](Enigma_spot/) | Pruebas de los motores (`move_dynamixel`, `test_dynamixel`) |
| [`docs/`](docs/) | Presentación del proyecto y tutorial de ROS 2 |
| [`.github/`](.github/) | Plantillas y configuración de GitHub |

## 🚀 Instalación y uso

### Requisitos

- Ubuntu con ROS 2 Lyrical [PENDIENTE: versión exacta de Ubuntu]
- Dependencias: `rclcpp`, `rclpy`, `ament_cmake_gtest`, `diagnostic_updater`

### Compilar

```bash
cd ~/ros2_ws
git clone https://github.com/Ceimtun-RAS/miniqbot.git src/miniqbot
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

### Ejecutar

```bash
# Stack completo del driver de motores
ros2 launch dynamixel_control_cpp dynamixel_stack.xml

# Visualizar el robot en RViz (un slider por articulación)
ros2 launch miniqbot_description display.launch.xml

# Pruebas unitarias
colcon test --packages-select dynamixel_control_cpp
```

> Consulta el [tutorial de ROS 2](docs/ros2_tutorial.md) si es tu primera vez con el proyecto.

## 🛠️ Desarrollo

El proyecto avanza por fases:

1. **Estado del arte:** cinemática de cuadrúpedos, tipos de marcha y ejemplos de URDF.
2. **Diseño mecánico:** modelado 3D, impresión de piezas y pruebas de ensamble con los motores.
3. **Cinemática y control:** cinemática directa e inversa de una pata, simulación en Gazebo y RViz, algoritmos de control.
4. **Ensamble y pruebas:** prueba de una pata, ensamble completo y pruebas de carga.
5. **Percepción y navegación:** mapeo con RealSense, LiDAR y visión por computadora.

### Hitos alcanzados

- ✅ Primer prototipo modelado en 3D y más de 3 versiones de patas ajustadas.
- ✅ Driver de AX-12A con nodos ROS 2, configuración YAML y pruebas unitarias.
- ✅ URDF del robot generado desde el CAD y visualizado en RViz.
- ✅ Prueba de carga con las 4 patas: **1.9 kg**.
- ✅ Código para levantarse y acostarse.
- ✅ La cámara RealSense reconoce objetos y mapea cuartos en nubes de puntos.
- 🔄 Marcha de paso y de 3 apoyos: [PENDIENTE: confirmar estado].
- ⏳ Control de equilibrio y detección de contacto con el suelo.
- ⏳ Caminata autónoma en terrenos irregulares.

## 📷 Evidencias

[PENDIENTE: fotos del prototipo]
[PENDIENTE: video de la prueba de carga y de levantarse/acostarse]
[PENDIENTE: captura de RViz con el URDF]

## ✅ Conclusiones

- [PENDIENTE: conclusiones del equipo]

## 📚 Referencias

- ROS 2 Documentation: https://docs.ros.org
- Dynamixel AX-12A, e-Manual de ROBOTIS: https://emanual.robotis.com
- Dynamixel Wizard 2: https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/
- ANYbotics ANYmal, MIT Cheetah 3, IIT HyQReal y Ghost Robotics Vision 60, como referencias de la industria.

## 📄 Licencia

Este proyecto se distribuye bajo la licencia incluida en [`LICENSE`](LICENSE).

</div>
