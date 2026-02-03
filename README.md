# Deep Q-Network (DQN) for Robot Navigation

Este paquete implementa un agente de aprendizaje por refuerzo utilizando Deep Q-Network (DQN) para la navegación de un robot móvil en Stage. El robot aprende a navegar hacia un objetivo evitando obstáculos utilizando datos de un sensor LiDAR 2D.

## Descripción

El proyecto entrena a un robot para navegar en un entorno simulado de Gazebo. Utiliza un perceptrón multicapa (MLP) para aproximar la función Q, tomando lecturas de LiDAR y la posición relativa del objetivo como estado.

### Características Principales
- Implementación de DQN utilizando `MLPRegressor` de scikit-learn.
- Procesamiento de datos LiDAR para representación del estado.
- Sistema de recompensas para navegación y evasión de obstáculos.
- Entorno de simulación en Gazebo.

## Instalación y Compilación

Para compilar el paquete, asegúrate de estar en la raíz de tu espacio de trabajo de ROS 2 y ejecuta:

```bash
colcon build --packages-select dqn_robot_navigation
source install/setup.bash
```

## Uso

### Entrenamiento
Para iniciar el proceso de entrenamiento del agente DQN:

```bash
ros2 launch dqn_robot_navigation train_dqn.launch.py
```

### Prueba
Para evaluar el modelo entrenado y ver cómo se comporta el robot:

```bash
ros2 launch dqn_robot_navigation test_dqn.launch.py model_path:=<direccion_hacia_tu_modelo>
```

## Modelo Final
Dentro de la carpeta assets se encuentra la carpeta de los modelos guardados a lo largo del entrenamiento, al igual que una imagen donde se encuetran las gráficas del entrenamiento. EL usado para realizar las pruebas es model_final.pkl.

## Herramientas Útiles

Comandos útiles para la gestión del entorno durante el desarrollo:

- **Reiniciar el entorno de Gazebo:**
  ```bash
  ros2 service call /reset_world std_srvs/srv/Empty
  ```

- **Ver posición de odometría:**
  ```bash
  ros2 topic echo /odom | grep -A 3 "position:"
  ```

## Estructura del Paquete

- `dqn_agent.py`: Implementación del agente DQN.
- `environment.py`: Interfaz con el entorno de simulación (manejo de sensores, acciones y recompensas).
- `train_node.py`: Nodo principal para el bucle de entrenamiento.
- `test_node.py`: Nodo para ejecutar y probar el modelo entrenado.
