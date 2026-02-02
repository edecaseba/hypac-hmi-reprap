# Firmware del Nodo de Interfaz (HMI) - `hidraulica_pantalla_hypac_idf`

Este proyecto contiene el firmware para la Interfaz Hombre-Máquina (HMI) de la compactadora hidráulica. Está desarrollado sobre el framework ESP-IDF para un microcontrolador **ESP32**.

## Arquitectura y Responsabilidades

La HMI es el punto de interacción del operador con la máquina. Su responsabilidad es visualizar datos de forma clara, proporcionar acceso a diagnósticos y ejecutar análisis de datos no críticos en el borde (Edge Computing).

### Responsabilidades Clave:
- **Visualización de Datos:** Muestra el estado operativo de la máquina (marcha, potencia, etc.) en una pantalla LCD izquierda y datos de diagnóstico/salud (horómetro, voltaje, alertas) en una pantalla derecha.
- **Interfaz de Usuario:** Proporciona un menú de servicio protegido por PIN para calibración, visualización de logs y configuración. La interacción se realiza mediante un encoder rotativo.
- **Mantenimiento Predictivo (TinyML):** Analiza en tiempo real los datos de corriente de las válvulas para detectar anomalías como inestabilidad o desgaste, alertando al operador antes de una falla.
- **Comunicación:** Actúa como el nodo maestro en el bus CAN, solicitando datos a la ECU y enviando comandos de configuración o calibración.

---

## Estructura del Software

El firmware utiliza un modelo de tareas de FreeRTOS para separar la lógica de UI, la comunicación y el análisis de datos.

### Tareas Principales (FreeRTOS):
*   `app_main` (UI Task, Prioridad Media): Gestiona la máquina de estados de la UI, procesa la entrada del encoder y coordina el renderizado de las pantallas.
*   `can_rx_task` (Prioridad Alta): Tarea de alta prioridad dedicada a recibir y decodificar mensajes CAN, actualizando un modelo de datos global protegido por un mutex.
*   `anomaly_check_task` (Prioridad Baja): Tarea periódica que ejecuta los cálculos estadísticos más pesados del `AnomalyDetector` para no impactar la fluidez de la UI.

### Módulos Clave:
*   **`u8g2` (Librería Gráfica):** Se utiliza para controlar las dos pantallas LCD ST7920 en modo SPI por software. Un callback (`u8x8_gpio_and_delay`) gestiona el direccionamiento de los pines compartidos y los Chip Select individuales.
*   **`AnomalyDetector.h/.cpp`:** Un singleton que implementa la lógica de "TinyML".
    - Calcula la **desviación estándar** para detectar inestabilidad en las válvulas.
    - Utiliza un filtro **EMA (Exponential Moving Average)** para detectar tendencias de desgaste.
    - Su estado (ON/OFF) es configurable por el usuario y se guarda en la **NVS Flash** del ESP32.
*   **Jerarquía de Alertas:** El sistema diferencia visualmente entre:
    - **Alertas Rojas (Críticas):** Mensajes a pantalla completa (ej. "SIN CONEXION").
    - **Alertas Amarillas (Advertencias):** Texto parpadeante no bloqueante (ej. "CICLAR FRENO").
    - **Alertas Informativas:** Iconos discretos (ej. llave de mantenimiento).

---

## Periféricos Utilizados

- **GPIO:** Para el control por software de las pantallas SPI, la lectura de los encoders rotativos y el control de buzzers.
- **TWAI (CAN):** Para la comunicación a 500 kbit/s con el nodo ECU.
- **NVS (Non-Volatile Storage):** Para almacenar la configuración del monitor de IA.

---

## Compilación y Carga

1.  **Configurar el entorno ESP-IDF:**
    ```bash
    . $HOME/esp/idf/export.sh
    ```
2.  **Compilar el proyecto:**
    ```bash
    idf.py build
    ```
3.  **Cargar el firmware en el ESP32:**
    ```bash
    idf.py -p /dev/ttyUSB0 flash monitor
    ```
    (Reemplaza `/dev/ttyUSB0` con tu puerto serie).# hypac-hmi-reprap
