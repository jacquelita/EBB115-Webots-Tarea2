"""
UNIVERSIDAD DE EL SALVADOR
FACULTAD DE INGENIERÍA Y ARQUITECTURA
ESCUELA DE INGENIERÍA DE SISTEMAS INFORMÁTICOS
SISTEMAS EMBEBIDOS I - 2026

Controlador de Navegación Autónoma y Evasión de Obstáculos para el Robot E-Puck.
Algoritmo: Reactivo basado en umbrales de proximidad (Seguidor de contornos / evasión).
"""

from controller import Robot, DistanceSensor, Motor, LED
import sys

# =========================================================================
# 1. CONFIGURACIÓN E INICIALIZACIÓN DEL ENTORNO
# =========================================================================

# Inicializar la instancia del objeto Robot para interactuar con Webots
robot = Robot()

# Obtener el paso de tiempo básico del mundo actual (Time Step en milisegundos)
TIME_STEP = int(robot.getBasicTimeStep())

# Definir la velocidad máxima permitida para los motores del e-puck (en rad/s)
MAX_SPEED = 6.28  

# =========================================================================
# 2. CONFIGURACIÓN DE ACTUADORES (Motores y LEDs)
# =========================================================================

# Inicializar los motores de tracción diferencial (rueda izquierda y derecha)
left_motor = robot.getDevice('left motor')
right_motor = robot.getDevice('right motor')

# Configurar los motores en modo de control de velocidad (posición infinita)
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

# Establecer la velocidad inicial de los motores en cero (detenido)
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# Inicializar los LEDs indicadores de estado interno del robot
led0 = robot.getDevice('led0')  # LED frontal (Indicador de obstáculo al frente)
led1 = robot.getDevice('led1')  # LED derecho (Indicador de giro a la derecha)
led0.set(0) # Apagado por defecto
led1.set(0) # Apagado por defecto

# =========================================================================
# 3. CONFIGURACIÓN DE SENSORES (Proximidad Infrarroja)
# =========================================================================

# Lista de nombres de los sensores de proximidad integrados en el chasis del e-puck
# Se seleccionan los frontales (ps0, ps7) y los laterales (ps1, ps2, ps5, ps6)
ps_names = ['ps0', 'ps1', 'ps2', 'ps5', 'ps6', 'ps7']
sensors = {}

# Ciclo para habilitar cada sensor de proximidad usando el TIME_STEP de la simulación
for name in ps_names:
    sensors[name] = robot.getDevice(name)
    sensors[name].enable(TIME_STEP)

# Umbral crítico de proximidad. Valores analógicos de sensor IR mayores a 80.0
# indican una proximidad peligrosa a las paredes del laberinto.
OBSTACLE_THRESHOLD = 80.0 

# =========================================================================
# 4. BUCLE PRINCIPAL DE NAVEGACIÓN (Ciclo de Ejecución)
# =========================================================================

# El bucle se ejecuta continuamente hasta que finalice la simulación en Webots
while robot.step(TIME_STEP) != -1:
    
    # Lectura y almacenamiento de los valores actuales de cada sensor mapeado
    ps_values = {name: sensors[name].getValue() for name in ps_names}
    
    # Configuración de la velocidad crucero por defecto (Ruta libre / Avanzar recto)
    left_speed = MAX_SPEED * 0.7
    right_speed = MAX_SPEED * 0.7
    
    # ---------------------------------------------------------------------
    # TOMA DE DECISIONES / ALGORITMO DE EVASIÓN DE OBSTÁCULOS
    # ---------------------------------------------------------------------
    
    # CASO A: Detección de obstáculo frontal o ligeramente inclinado a la derecha
    if ps_values['ps0'] > OBSTACLE_THRESHOLD or ps_values['ps1'] > OBSTACLE_THRESHOLD:
        # Modificar velocidades para ejecutar un giro rápido sobre su propio eje a la izquierda
        left_speed = -MAX_SPEED * 0.4
        right_speed = MAX_SPEED * 0.5
        
        # Señalización mediante LEDs: Encender alerta frontal por bloqueo inminente
        led0.set(1)
        led1.set(0)
        
    # CASO B: Detección de obstáculo en el flanco izquierdo (pared lateral cercana)
    elif ps_values['ps7'] > OBSTACLE_THRESHOLD or ps_values['ps6'] > OBSTACLE_THRESHOLD:
        # Modificar velocidades para corregir rumbo girando de forma fluida a la derecha
        left_speed = MAX_SPEED * 0.5
        right_speed = -MAX_SPEED * 0.4
        
        # Señalización mediante LEDs: Encender LED lateral derecho indicando la corrección
        led0.set(0)
        led1.set(1)
        
    # CASO C: Entorno despejado (Trayectoria estable sin colisiones inmediatas)
    else:
        # Mantener el rumbo lineal estable hacia adelante
        # Restablecer el estado de los LEDs para indicar "Exploración en curso"
        led0.set(0)
        led1.set(0)

    # ---------------------------------------------------------------------
    # CONTROL DE LOS ACTUADORES DE MOVIMIENTO
    # ---------------------------------------------------------------------
    # Enviar los comandos de velocidad finales calculados en las condiciones a las ruedas
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)