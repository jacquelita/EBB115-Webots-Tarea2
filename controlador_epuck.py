CODIGO:
# ==================================================================================
# ESTUDIANTE: INGRID JACQUELINE FRANCO DE LOPEZ
# CARNET: FL18007
# ASIGNATURA: SISTEMAS EMBEBIDOS I
# EVALUACIÓN: TAREA No. 2 - NAVEGACIÓN AUTÓNOMA REACTIVA EN LAZO CERRADO
# INSTITUCIÓN: UNIVERSIDAD DE EL SALVADOR (UES)
# DESCRIPCIÓN: Algoritmo reactivo para el robot e-puck en Webots utilizando
#              sensores IR, Luz, Giroscopio, Acelerómetro y Cámara.
# ==================================================================================

from controller import Robot, DistanceSensor, LightSensor, Gyro, Accelerometer, Camera, Motor, LED
import math

# =================================================================
# 1. INICIALIZACIÓN DEL ENTORNO Y HARDWARE
# =================================================================
robot = Robot()
TIME_STEP = int(robot.getBasicTimeStep())
dt = TIME_STEP / 1000.0  # Diferencial de tiempo en segundos

# Variables globales para la odometría y navegación
angulo_actual = 0.0
ultima_aceleracion_y = 0.0

# =================================================================
# 2. CONFIGURACIÓN DE SENSORES (ENTRADAS)
# =================================================================

# A. Proximidad (IR) - Requerimiento: Mínimo 4 (Usamos los 4 frontales clave)
ir_names = ['ps0', 'ps1', 'ps6', 'ps7']
ir_sensors = {name: robot.getDevice(name) for name in ir_names}
for sensor in ir_sensors.values():
    sensor.enable(TIME_STEP)

# B. Sensores de Luz - Requerimiento: Comportamiento reactivo (Búsqueda)
light_names = ['ls0', 'ls7']
light_sensors = {name: robot.getDevice(name) for name in light_names}
for sensor in light_sensors.values():
    sensor.enable(TIME_STEP)

# C. Giroscopio - Requerimiento: Control de giros precisos
gyro = robot.getDevice('gyro')
gyro.enable(TIME_STEP)

# D. Acelerómetro - Requerimiento: Detección de impactos / Estabilidad
accelerometer = robot.getDevice('accelerometer')
accelerometer.enable(TIME_STEP)

# E. Cámara - Requerimiento: Visualización del recorrido
camera = robot.getDevice('camera')
camera.enable(TIME_STEP)

# =================================================================
# 3. CONFIGURACIÓN DE ACTUADORES (SALIDAS)
# =================================================================

# Motores (Configuración en formato de velocidad continua)
left_motor = robot.getDevice('left motor')
right_motor = robot.getDevice('right motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# LEDs de la interfaz de estado interno
led0 = robot.getDevice('led0')  # Indicador de Giro / Evasión
led1 = robot.getDevice('led1')  # Indicador de Error / Impacto o Éxito

# CONSTANTES DE DISEÑO DEL ALGORITMO
MAX_SPEED = 6.28
IR_THRESHOLD = 80.0       # Umbral analógico para evadir muros
LIGHT_THRESHOLD = 1500.0   # Umbral donde se considera "zona iluminada" (Meta)
IMPACT_THRESHOLD = 4.5     # Sensibilidad ante frenazos bruscos en m/s²

# =================================================================
# 4. LAZO DE CONTROL CERRADO CONTINUO
# =================================================================
while robot.step(TIME_STEP) != -1:
    
    # -------------------------------------------------------------
    # ETAPA A: ADQUISICIÓN Y FILTRADO DE DATOS (LECTURAS)
    # -------------------------------------------------------------
    ir_values = {name: ir_sensors[name].getValue() for name in ir_names}
    light_values = {name: light_sensors[name].getValue() for name in light_names}
    
    # Integración del Giroscopio (Eje Z - Índice 2) para el ángulo
    gyro_values = gyro.getValues()
    velocidad_angular_z = gyro_values[2]
    angulo_actual += velocidad_angular_z * dt * (180.0 / math.pi) # Conversión a grados
    
    # Lectura del Acelerómetro (Eje Y - Índice 1 para avance frontal)
    acc_values = accelerometer.getValues()
    aceleracion_y_actual = acc_values[1]
    
    # Captura de fotogramas de la Cámara (Mantiene el periférico activo en el buffer)
    image = camera.getImage()

    # -------------------------------------------------------------
    # ETAPA B: ALGORITMO REACTIVO / TOMA DE DECISIONES
    # -------------------------------------------------------------
    
    # 1. Sistema de Seguridad Primario: Detección de impactos (Acelerómetro)
    diferencial_impacto = abs(aceleracion_y_actual - ultima_aceleracion_y)
    if diferencial_impacto > IMPACT_THRESHOLD:
        # ESTADO INTERNO: ERROR / IMPACTO CRÍTICO
        left_speed = -0.5 * MAX_SPEED
        right_speed = -0.3 * MAX_SPEED
        led0.set(1)
        led1.set(1)  # Ambos LEDs encendidos alertan falla física
        print(f"⚠️ IMPACTO DETECTADO. Ajustando estabilidad. Delta: {diferencial_impacto:.2f} m/s²")
        
    # 2. Comportamiento de Éxito o Orientación por Estímulo (Sensor de Luz)
    # Lógica inversa: Valores bajos de ls0/ls7 implican alta concentración de luz (Meta)
    elif light_values['ls0'] < LIGHT_THRESHOLD or light_values['ls7'] < LIGHT_THRESHOLD:
        # ESTADO INTERNO: META ALCANZADA / COMPORTAMIENTO FÓTICO
        left_speed = 0.0
        right_speed = 0.0
        led0.set(0)
        led1.set(1)  # LED fijo indicando llegada al objetivo lumínico
        print("🏆 META DETECTADA: Estímulo lumínico alcanzado con éxito.")
        
    # 3. Control de Navegación y Evasión de Obstáculos (Sensores IR + Giroscopio)
    else:
        # Evaluar presencia de obstáculos por flancos
        obstaculo_derecha = ir_values['ps0'] > IR_THRESHOLD or ir_values['ps1'] > IR_THRESHOLD
        obstaculo_izquierda = ir_values['ps6'] > IR_THRESHOLD or ir_values['ps7'] > IR_THRESHOLD
        
        if obstaculo_derecha:
            # ESTADO INTERNO: GIRO EVASIVO IZQUIERDA
            left_speed = -0.4 * MAX_SPEED
            right_speed = 0.4 * MAX_SPEED
            led0.set(1)  # LED0 encendido indica procesamiento de maniobra angular
            led1.set(0)
            
        elif obstaculo_izquierda:
            # ESTADO INTERNO: GIRO EVASIVO DERECHA
            left_speed = 0.4 * MAX_SPEED
            right_speed = -0.4 * MAX_SPEED
            led0.set(1)
            led1.set(0)
            
        else:
            # ESTADO INTERNO: AVANCE CRUCERO SEGURO
            left_speed = 0.6 * MAX_SPEED
            right_speed = 0.6 * MAX_SPEED
            led0.set(0)
            led1.set(0)  # LEDs apagados en ruta nominal despejada

    # -------------------------------------------------------------
    # ETAPA C: CONTROL DE SALIDA (ESCRITURA EN LOS MOTORES)
    # -------------------------------------------------------------
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)
    
    # Respaldar lecturas del acelerómetro para la siguiente iteración diferencial
    ultima_aceleracion_y = aceleracion_y_actual
