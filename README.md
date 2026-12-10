# `sidewalk_nav_ws` — Arquitectura ROS 2 de Navegación Autónoma Priorizando Aceras

Workspace ligero de ROS 2 (compatible con **Humble** y **Jazzy**) que ejecuta la arquitectura completa de nodos, tópicos, acciones, transformaciones TF2 y percepción semántica. Los nodos de sensores generan datos sintéticos; percepción, localización, planificación y control procesan los mensajes recibidos, sin sustituirlos por resultados fijos.

Utiliza paquetes estándar de ROS 2 (`rclpy`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `tf2_ros`, `message_filters`, `robot_state_publisher`) junto con `nav2_msgs` para exponer la interfaz estándar de acción `/navigate_to_pose`. No requiere Gazebo ni el stack completo de Nav2, y no añade dependencias Python como NumPy, OpenCV o `cv_bridge`.

> **Alcance del prototipo:** Este workspace tiene un propósito orientativo y de validación arquitectónica (topología de nodos, contratos de mensajes, frecuencias, sincronización y árbol TF2). Implementa versiones simplificadas y orientativas de los módulos descritos en la memoria técnica y no sustituye al despliegue de producción ni cubre todos los casos límite de un entorno urbano real. El código de este prototipo se ha implementado con asistencia de herramientas de IA a partir de la arquitectura, los contratos de interfaz y las pruebas de validación definidas en el informe.

![Arquitectura ROS 2](rqt_graph.svg)

## Estructura del Workspace

```text
sidewalk_nav_ws/
├── README.md
├── rqt_graph.svg
└── src/
    ├── robot_sensors_sim/      # Fuentes sintéticas de LiDAR, GNSS, IMU, encoders y cámara RGB-D
    ├── robot_perception_sim/   # Stub de segmentación semántica y detección 3D de bordillos en PointCloud2
    └── robot_navigation_sim/   # Localización fusionada, planificación y control reactivos, URDF y Launch
```

## Arquitectura: Nodos (14), Tópicos (16) y Acciones (1)

| Paquete | Nodo | Publica / Expone | Se suscribe |
| :--- | :--- | :--- | :--- |
| `robot_sensors_sim` | `lidar_node` | `/scan` (20 Hz) | — |
| `robot_sensors_sim` | `gnss_node` | `/gps/fix` (5 Hz) | — |
| `robot_sensors_sim` | `imu_node` | `/imu/data` (50 Hz) | — |
| `robot_sensors_sim` | `wheel_encoders_node` | `/odom` (30 Hz) | — |
| `robot_sensors_sim` | `camera_3d_node` | `/camera/color/image_raw`, `/camera/depth/image_rect_raw`, `/camera/color/camera_info`, `/camera/depth/camera_info` (15 Hz)<br>*(Opcional: `/camera/depth/color/points` si `publish_raw_pointcloud:=True`)* | — |
| `robot_perception_sim` | `camera_segmentation_node` | `/perception/semantic_mask` | `/camera/color/image_raw` |
| `robot_perception_sim` | `semantic_pointcloud_node` | `/perception/semantic_points` | `/perception/semantic_mask` + `/camera/depth/image_rect_raw` (`ApproximateTimeSynchronizer`, `slop=0.05` s), `/camera/color/camera_info` |
| `robot_navigation_sim` | `navsat_transform_node` | `/odometry/gps` | `/gps/fix`, `/imu/data`, `/odometry/filtered` |
| `robot_navigation_sim` | `ekf_local_node` | `/odometry/filtered` (30 Hz), TF2 (`odom -> base_link`) | `/odom`, `/imu/data` |
| `robot_navigation_sim` | `ekf_global_node` | `/odometry/global` (30 Hz), TF2 (`map -> odom`) | `/odom`, `/imu/data`, `/odometry/gps` |
| `robot_navigation_sim` | `bt_navigator` | `/goal_pose` (1 Hz)<br>Action Server: `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) | — |
| `robot_navigation_sim` | `planner_server` | `/plan` | `/goal_pose`, `/odometry/filtered`, `/scan`, `/perception/semantic_points` |
| `robot_navigation_sim` | `controller_server` | `/cmd_vel` (10 Hz) | `/plan`, `/odometry/filtered`, `/scan`, `/perception/semantic_points` |
| `robot_state_publisher` | `robot_state_publisher` | `/tf_static` desde `urdf/robot.urdf` | — |

### Flujo de Datos y Procesamiento

* **Sensores sintéticos:** `lidar_node` publica un barrido mayormente libre con un obstáculo frontal. `gnss_node` desplaza la posición hacia el Este a una velocidad nominal de `0.3 m/s` (unos `0.06 m` por actualización a 5 Hz), con una perturbación sinusoidal determinista de hasta 2 cm. `camera_3d_node` precalcula una escena RGB-D de `64×48` con proyección pinhole: el robot circula sobre la acera (`y = 0.25 m`) con un desnivel de `15 cm` hacia la calzada (`y = 0.40 m`) a `0.34 m` a su derecha.
* **Percepción semántica y geometría 3D:** `camera_segmentation_node` actúa como *stub* ligero de un modelo de segmentación semántica por Deep Learning (que en producción recibiría la imagen vía `cv_bridge`), emitiendo la máscara `mono8` de superficies (`0` fondo, `1` acera, `2` calzada) y preservando la cabecera original. `semantic_pointcloud_node` sincroniza esa máscara con `/camera/depth/image_rect_raw`, retroproyecta los puntos con `fx`, `fy`, `cx` y `cy` de `/camera/color/camera_info`, filtra el rango `0.5–4.5 m` y etiqueta el bordillo (`3`) mediante validación geométrica del salto vertical (~15 cm) y su pendiente lateral en `camera_optical_frame`.
* **Localización:** `ekf_local_node` combina `/odom` con `/imu/data` y publica la odometría continua `/odometry/filtered` y solo la TF `odom -> base_link`. `navsat_transform_node` espera un fix GNSS válido, IMU y odometría filtrada iniciales; fija un datum y convierte las coordenadas geográficas a desplazamiento local ENU, orientado por el rumbo inicial de la IMU. Transfiere la covarianza GNSS a `/odometry/gps`. `ekf_global_node` combina `/odom`, `/imu/data` y `/odometry/gps`, publica `/odometry/global` y solo la TF `map -> odom`, sin realimentar el EKF local.
* **Planificación y control:** `planner_server` usa `/odometry/filtered`, `/goal_pose`, `/scan` y `/perception/semantic_points` para ajustar los waypoints intermedios según acera, bordillo, calzada y obstáculos. `controller_server` sigue `/plan` con la pose filtrada, modula la velocidad ante obstáculos frontales y corrige el rumbo ante puntos semánticos cercanos.

### Árbol de Transformaciones (TF2)

```text
map
 └── odom                      (dinámico, ekf_global_node a 30 Hz)
      └── base_link            (dinámico, ekf_local_node a 30 Hz; frame de la IMU)
           ├── laser_link      (fijo: xyz="0.20 0.0 0.15")
           ├── gps_link        (fijo: xyz="-0.10 0.0 0.30")
           └── camera_link     (fijo: xyz="0.25 0.0 0.25")
                └── camera_optical_frame  (fijo: rpy="-π/2 0 -π/2", convención REP-103)
```

### Notas Técnicas de Diseño

* **Sincronización semántica RGB-D:** `camera_3d_node` publica color, profundidad y ambos `CameraInfo` con exactamente el mismo `timestamp`. `camera_segmentation_node` preserva `msg.header` al publicar `/perception/semantic_mask` (`mono8`), permitiendo que `ApproximateTimeSynchronizer` (`queue_size=10`, `slop=0.05` s) en `semantic_pointcloud_node` empareje máscara y profundidad de forma continua.
* **Codificación de clases y detección geométrica de bordillos:** el *stub* de segmentación 2D asigna únicamente clases de superficie (`0` fondo, `1` acera, `2` calzada) sin heurísticas de color para bordillos. La clase `3` (bordillo) se genera en `semantic_pointcloud_node` al detectar en 3D un salto de altura de `0.08–0.25 m` con pendiente pronunciada dentro del rango `0.5–4.5 m`, empaquetando el resultado en `PointCloud2` con los campos `x, y, z` (`FLOAT32`), `label` (`UINT8`) y `confidence` (`FLOAT32`, valor `1.0`) para `planner_server` y `controller_server`.
* **Localización ligera:** `ekf_local_node` y `ekf_global_node` separan las transformaciones `odom -> base_link` y `map -> odom` conforme a REP-105, evitando ciclos y TF duplicadas. Combinan los datos suscritos sin implementar un EKF probabilístico completo; para producción pueden sustituirse por dos instancias de `robot_localization` o una solución equivalente.
* **Interfaces y alcance Nav2:** se conservan los nombres de nodos, tópicos y la acción estándar (`bt_navigator`, `planner_server`, `controller_server`, `/navigate_to_pose`). La planificación y el control son implementaciones ligeras de esta arquitectura, no el stack completo de Nav2. Se omiten *namespaces*, `use_sim_time` y `nav2_lifecycle_manager`; `/tf_static` conserva QoS *Transient Local*.
* **Simplificación de cámara y bordillo:** en el robot real la cámara se monta inclinada hacia el suelo y los puntos deben proyectarse mediante TF2 a un marco alineado con el suelo antes de medir el desnivel del bordillo. El generador sintético de este prototipo asume la cámara nivelada para simplificar el cálculo geométrico. Las acciones completas de Nav2 también se simplifican mediante los tópicos `/goal_pose` y `/plan`.
* **Simplificaciones y casos límite no cubiertos:** al tratarse de una implementación ligera sin dependencias de visión por computador ni simulador físico, se omiten componentes de producción como la inferencia con red neuronal real (`cv_bridge`), el plugin `SemanticCostmapLayer` en C++ sobre `nav2_costmap_2d`, un EKF probabilístico completo y la gestión de casos límite (degradación visual, inclinación del terreno, TTL de celdas o discriminación de obstáculos aislados con una altura similar a la de un bordillo, que en esta versión se tratan de forma conservadora como desnivel).

## Requisitos

Asegúrate de tener instalados `nav2_msgs` y `robot_state_publisher` para tu distribución de ROS 2 (`humble` o `jazzy`):

```bash
sudo apt update
sudo apt install -y \
  ros-$ROS_DISTRO-nav2-msgs \
  ros-$ROS_DISTRO-robot-state-publisher \
  ros-$ROS_DISTRO-message-filters
```

## Compilación y Ejecución

```bash
cd sidewalk_nav_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_navigation_sim full_architecture.launch.py
```

## Verificación Rápida

En una segunda terminal (tras hacer `source install/setup.bash`):

```bash
# Comprobar flujo continuo de la nube semántica sincronizada
ros2 topic hz /perception/semantic_points

# Enviar un objetivo manual al Action Server /navigate_to_pose
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 15.0, y: 3.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

## Visualización con `rqt_graph`

En una terminal con ROS 2 cargado:

```bash
rqt_graph
```

Para reproducir un grafo limpio como el incluido en `rqt_graph.svg`:
1. Selecciona **`Nodes/Topics (all)`** en el desplegable superior izquierdo.
2. Deja **desmarcadas** las casillas **`Hide: Dead sinks`**, **`Hide: Leaf topics`** y **`tf`** para mantener visibles `/cmd_vel`, `/odometry/global` y `/tf`.
3. En el filtro de exclusión de tópicos, oculta los de sistema:
   `-/rosout, -/parameter_events, -/tf_static`
4. Exporta a SVG o PNG desde el botón de guardar imagen.