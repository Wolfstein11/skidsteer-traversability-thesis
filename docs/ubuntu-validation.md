# Validación pendiente en Ubuntu 24.04

**Estado:** no se ha compilado ni ejecutado el modelo en ROS 2 o Gazebo. Las pruebas CI solo inspeccionan XML y sintaxis Python.

## 1. Entorno base

Instalar ROS 2 Jazzy, Gazebo Harmonic y su integración `ros_gz` desde las instrucciones oficiales:
- https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
- https://gazebosim.org/docs/harmonic/ros_installation/

Instalar herramientas (una vez configurados los repositorios oficiales):

```bash
sudo apt update
sudo apt install -y ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-ros-gz python3-colcon-common-extensions python3-vcstool
```

Comprobar versiones con `printenv ROS_DISTRO`, `gz sim --versions` y `nvidia-smi`.
No modificar CUDA/CuPy todavía.

## 2. Descargar y compilar

```bash
git clone https://github.com/Wolfstein11/skidsteer-traversability-thesis.git
cd skidsteer-traversability-thesis
git switch feature/ros2-robot-scaffold
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install --packages-select skidsteer_description
source install/setup.bash
cd ..
```

## 3. Validar las dos variantes URDF/Xacro

```bash
ros2 run xacro xacro ros2_ws/src/skidsteer_description/urdf/skidsteer.urdf.xacro suspension:=false > /tmp/rigid.urdf
ros2 run xacro xacro ros2_ws/src/skidsteer_description/urdf/skidsteer.urdf.xacro suspension:=true > /tmp/suspended.urdf
gz sdf -p /tmp/rigid.urdf > /tmp/rigid.sdf
gz sdf -p /tmp/suspended.urdf > /tmp/suspended.sdf
```

Comprobar a mano que las cuatro articulaciones giratorias existen en ambos modelos y que, en la segunda variante, aparecen cuatro articulaciones prismáticas. **La sintaxis de resorte de la extensión URDF/Gazebo puede necesitar adaptaciones**: inspeccionar el SDF generado y comprobar la existencia de `spring_stiffness`, `spring_reference` y `damping` antes de interpretar que hay suspensión funcional.

## 4. Prueba de simulación

```bash
ros2 launch skidsteer_description sim.launch.py suspension:=false
```

En otra terminal comprobar `gz topic -l` y, si existe `/model/skidsteer/cmd_vel`, probar una velocidad baja:

```bash
gz topic -t /model/skidsteer/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.15}, angular: {z: 0.2}'
```

Repetir con `suspension:=true` y comprobar contacto, deflexión de los cuatro ejes y estabilidad. Si el robot se invierte, se hunde, vibra o gira en sentido incorrecto, registrar los parámetros y corregir antes de avanzar.

**Importante:** este primer lanzamiento usa mensajes Gazebo y no incluye todavía un puente `ros_gz_bridge` para Nav2, IMU, LiDAR ni odometría ROS. Todo eso está pendiente.

## 5. Descarga posterior de las dependencias

Solo después de verificar la simulación básica:

```bash
bash scripts/import_dependencies.sh references
bash scripts/import_dependencies.sh
```

Las dependencias están vinculadas a ramas, **no a commits fijos**. Registrar SHAs para reproducibilidad y comprobar sus licencias.

## Checklist de aceptación

- [ ] Xacro rígido se expande sin errores.
- [ ] Xacro suspendido se expande sin errores.
- [ ] URDF a SDF preserva articulaciones y parámetros de resorte/amortiguamiento.
- [ ] Gazebo Harmonic arranca el mundo y genera el robot.
- [ ] Se mueve y gira con las cuatro ruedas, a baja velocidad.
- [ ] Se verifican las direcciones de giro, los contactos y la odometría.
- [ ] La suspensión no presenta oscilaciones numéricas inestables.
- [ ] Se registran versiones, logs y capturas de resultados.
- [ ] Se comparan variantes rígida y suspendida en igualdad de condiciones.

No declarar validación física de la cinemática ni de la suspensión basándose solo en estas simulaciones.
