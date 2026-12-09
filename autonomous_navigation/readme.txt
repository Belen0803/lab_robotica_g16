# Autonomous Navigation
El sistema permite alcanzar objetivos individuales ('/goal_pose') y seguir trayectorias completas ('/path') evitando colisiones en tiempo real mediante sensor LiDAR 2D.


autonomous_navigation/
├── autonomous_navigation/
│   ├── __init__.py
│   ├── robot_controller_ej13.py   # Nodo principal de control y seguimiento de rutas
│   └── path_publisher.py     # Nodo auxiliar para publicar trayectorias desde YAML
├── config/
│   ├── challenge_reactive.rviz
│   └── path.yaml
├── launch/
│   ├── challenge_reactive.launch.xml
│   └── path_publisher.launch.xml
├── metrics_reactive_goal.txt # Métricas de evaluación en modo objetivo único
├── metrics_reactive_path.txt # Métricas de evaluación en modo seguimiento de trayectoria
├── package.xml
├── setup.py
└── README.md


# 1. Estructura del código
	# Nodos del paquete
		* 'robot_controller' ('autonomous_navigation/robot_controller.py'): Nodo principal encargado del control de movimiento local del TurtleBot 3. Recibe el destino individual ('/goal_pose') o la trayectoria completa ('/path'), procesa las lecturas del LiDAR ('/scan') y publica comandos de velocidad ('/cmd_vel') a 10 Hz para navegar evitando obstáculos.

		* 'path_publisher' ('autonomous_navigation/path_publisher.py'): Nodo auxiliar de apoyo para pruebas que lee una secuencia de coordenadas desde un archivo YAML ('config/path.yaml') y las publica como un mensaje 'nav_msgs/msg/Path' en el tópico '/path'.

# 2. Interfaces nodos
 | Topic | Tipo de mensaje
	* Nodo 'robot_controller'
		subscribe topic
		| '/scan' | 'sensor_msgs/msg/LaserScan' 
		| '/goal_pose' | 'geometry_msgs/msg/PoseStamped' 
		| '/path' | 'nav_msgs/msg/Path' 
		| '/tf', '/tf_static' | 'tf2_msgs/msg/TFMessage' 
		publish
		| '/cmd_vel' | 'geometry_msgs/msg/TwistStamped'
	* Nodo 'path_publisher'
		publish
		|'/path' | ('nav_msgs/msg/Path')
	
# 3. Instrucciones de compilación y lanzamiento
	EVALUATION
	1. Asegurarse que modo se quiere lanzar
	Si se usa evaluación en modo objetivo asegurarse que en evaluation_reactive.launch.xml <param name="path_following" value="false"/> este a false.
	Si se usa evaluación en modo de seguimiento de trayectoria asegurarse que  en evaluation_reactive.launch.xml <param name="path_following" value="true"/> este a true.

	Desde la carpeta raíz del espacio de trabajo :
	 2. compilamos los archivos modificados
	colcon build --symlink-install --packages-select autonomous_navigation
	colcon build --symlink-install --packages-select challenge_evaluation
	
	3. terminal 1
	source install/setup.bash
	ros2 launch challenge_evaluation robotics_challenge_reactive.launch.xml
	
	4. terminal 2
	source install/setup.bash
	ros2 launch challenge_evaluation evaluation_reactive.launch.xml


   	CHALLENGE
	colcon build --symlink-install --packages-select autonomous_navigation
	2.terminal 1
	source install/setup.bash
	ros2 launch autonomous_navigation challenge_reactive.launch.xml
	3. terminal 2
	source install/setup.bash
	ros2 run autonomous_navigation robot_controller


	
	 



