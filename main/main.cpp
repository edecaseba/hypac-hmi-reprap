/**
 * @file main.cpp
 * @brief Firmware para Pantalla Hypac (Receptor) - Versión ESP-IDF
 * @board ESP32-S3 DevKit C1
 */

// C++ Standard Library & Project C++ Headers
#include <cmath> // For sin/cos in gauge
#include "AnomalyDetector.h"

// C Standard Library
#include "sdkconfig.h"
#include <stdio.h>
#include <string.h>

// FreeRTOS & ESP-IDF C Headers
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h" // Ya estaba, pero es crítico
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h" // Para esp_rom_delay_us

// Other C/Project Headers
#include "u8g2.h" // Requiere componente u8g2 instalado
#include "logo.h"
#include "shared_can_defs.h"

// Silenciar advertencia de driver legacy para TWAI - Incluir después de otros headers
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcpp"
#include "driver/twai.h"
#pragma GCC diagnostic pop

// --- ESTADO GLOBAL UI ---
enum CalibState {
    CAL_IDLE,
    CAL_WAIT_CENTER,
    CAL_WAIT_MIN,
    CAL_WAIT_MAX,
    CAL_SUMMARY,
    CAL_CONFIRM_SAVE,
    CAL_SAVING
};
CalibState g_calibState = CAL_IDLE;
int64_t g_encRBtnPressTime = 0;

// Forward Declarations
void drawPinEntryScreen(void);

static const char *TAG = "PANTALLA_MAIN";

// --- DEFINICIÓN DE PINES ---
#define CAN_TX_PIN      GPIO_NUM_5
#define CAN_RX_PIN      GPIO_NUM_4

// --- CONFIGURACIÓN DUAL SCREEN (RAMPS 1.4 MODULES) ---

// Pines Compartidos (Software SPI)
#define LCD_CLK_PIN     GPIO_NUM_18 // E (Shared)
#define LCD_MOSI_PIN    GPIO_NUM_23 // RW (Shared)

// Módulo Izquierdo (Operativo)
#define LCD_LEFT_CS     GPIO_NUM_15 // RS
#define BUZZER_LEFT     GPIO_NUM_19
#define ENC_L_A         GPIO_NUM_32
#define ENC_L_B         GPIO_NUM_33
#define ENC_L_BTN       GPIO_NUM_25

// Módulo Derecho (Diagnóstico)
#define LCD_RIGHT_CS    GPIO_NUM_16 // RS
#define BUZZER_RIGHT    GPIO_NUM_21
#define ENC_R_A         GPIO_NUM_14
#define ENC_R_B         GPIO_NUM_27
#define ENC_R_BTN       GPIO_NUM_26

// --- CONSTANTES ---
#define BLINK_INTERVAL  500 // ms
#define LINE_HEIGHT     12
#define TOP_MARGIN      10
#define WARNING_Y_POS   62
#define CAN_TIMEOUT_US  1000000 // 1 segundo (microsegundos)

// --- VARIABLES GLOBALES ---

// Para alertas visuales parpadeantes (amarillas)
bool g_warningIsVisible = true;

u8g2_t u8g2_left;  // Pantalla Izquierda
u8g2_t u8g2_right; // Pantalla Derecha

enum class EventType : uint8_t { SYS_BOOT = 0, ESTOP_ACTIVE = 1, OVERCURRENT_PEAK = 2, OVERHEAT_WARN = 3 };
const char* eventTypeToString(EventType type) {
    switch(type) {
        case EventType::SYS_BOOT: return "BOOT";
        case EventType::ESTOP_ACTIVE: return "E-STOP";
        case EventType::OVERCURRENT_PEAK: return "I-PEAK";
        case EventType::OVERHEAT_WARN: return "HI-TEMP";
        default: return "UNKN";
    }
}

struct MachineState {
    bool waitingBrakeCycle;
    bool machineMoving;
    bool speedHigh;
    bool vibeActive;
    bool brakeReleased; // True if brake is released
    bool hydFilterClogged;
    bool airFilterClogged;
    bool neutralLockout;
    bool serviceOilReq;
    bool serviceValveReq;
    uint8_t joystickPWM;
};

struct ErrorRecord {
    uint8_t code;
    float hours;
};

struct DiagData {
    uint16_t joystickRaw;
    uint16_t solenoid_mA;
    uint16_t battery_mV;
    int16_t temp_c10;
};

struct EventLogRecord {
    uint8_t type;
    float timestamp;
};

// --- MODELO DE DATOS Y ESTADO DE UI (SECCIÓN CRÍTICA) ---
SemaphoreHandle_t g_dataMutex;

struct HmiDataModel {
    MachineState machineState;
    DiagData diagData;
    ErrorRecord errorLog[5];
    EventLogRecord eventLog[20];
    float engineHours;
    uint8_t errorCode;
    bool isConnected;
    bool isEcuFrozen;
} g_hmiData;

enum UiState { UI_DASHBOARD, UI_PIN_ENTRY, UI_WAITING_AUTH, UI_SERVICE_MENU, UI_TEMP_MESSAGE, UI_PIN_CHANGE_OLD, UI_PIN_CHANGE_NEW, UI_PIN_CHANGE_CONFIRM };
enum ServicePage { PAGE_INPUTS, PAGE_LOGS, PAGE_EVENTS, PAGE_CALIBRATION, PAGE_CONFIG, PAGE_AI_CONFIG };

struct HmiUiState {
    UiState state = UI_DASHBOARD;
    ServicePage servicePage = PAGE_INPUTS;
    CalibState calibState = CAL_IDLE;
    char enteredPin[7] = "000000";
    int pinDigitIndex = 0;
    char oldPin[7] = {0};
    char newPin[7] = {0};
    char tempMessage[32];
    int64_t tempMessageEndTime = 0;
    int eventLogOffset = 0;
    int64_t encRBtnPressTime = 0;
    bool redrawRequired = true;
} g_ui;


// --- IMPLEMENTACIÓN LOCAL DE BYTE CALLBACK PARA ST7920 SW SPI ---
// Implementamos esto aquí para evitar errores de linker con la librería u8g2
uint8_t u8x8_byte_st7920_sw_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    uint8_t i, b;
    uint8_t take_data_mask;

    switch(msg) {
        case U8X8_MSG_BYTE_SEND:
            take_data_mask = 0x0f0;
            while( arg_int > 0 ) {
                b = *(uint8_t *)arg_ptr;
                for( i = 0; i < 2; i++ ) {
                    u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_DATA, b & take_data_mask, NULL);
                    u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 0, NULL);
                    u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 1, NULL);
                    b <<= 4;
                }
                arg_int--;
                arg_ptr = (uint8_t *)arg_ptr + 1;
            }
            break;
        case U8X8_MSG_BYTE_INIT:
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_AND_DELAY_INIT, 0, NULL);
            break;
        case U8X8_MSG_BYTE_SET_DC:
            break;
        case U8X8_MSG_BYTE_START_TRANSFER:
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_CS, 1, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 0, NULL);
            
            // Enviar byte de inicio: 11111, syn, rw=0, rs=0 => 0xF8
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_DATA, 0x0f8, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 0, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 1, NULL);
            
            // Enviar 4 bits bajos (0000)
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_DATA, 0x000, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 0, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 1, NULL);
            break;
        case U8X8_MSG_BYTE_END_TRANSFER:
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_CS, 0, NULL);
            break;
        default:
            return 0;
    }
    return 1;
}

// --- CALLBACK DE HARDWARE PARA U8G2 (SW SPI en ESP-IDF) ---
uint8_t u8x8_gpio_and_delay(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    switch (msg) {
        case U8X8_MSG_GPIO_AND_DELAY_INIT:
            gpio_set_direction((gpio_num_t)LCD_CLK_PIN, GPIO_MODE_OUTPUT);
            gpio_set_direction((gpio_num_t)LCD_MOSI_PIN, GPIO_MODE_OUTPUT);
            gpio_set_direction((gpio_num_t)LCD_LEFT_CS, GPIO_MODE_OUTPUT);
            gpio_set_direction((gpio_num_t)LCD_RIGHT_CS, GPIO_MODE_OUTPUT);
            break;
        case U8X8_MSG_DELAY_MILLI: vTaskDelay(pdMS_TO_TICKS(arg_int)); break;
        case U8X8_MSG_DELAY_10MICRO:
            esp_rom_delay_us(10);
            break;
        case U8X8_MSG_DELAY_100NANO:
            esp_rom_delay_us(1);
            break;
        case U8X8_MSG_GPIO_SPI_CLOCK:
            gpio_set_level((gpio_num_t)LCD_CLK_PIN, arg_int);
            break;
        case U8X8_MSG_GPIO_SPI_DATA:
            gpio_set_level((gpio_num_t)LCD_MOSI_PIN, arg_int);
            break;
        case U8X8_MSG_GPIO_CS:
            if (u8x8 == u8g2_GetU8x8(&u8g2_left)) gpio_set_level((gpio_num_t)LCD_LEFT_CS, arg_int);
            else if (u8x8 == u8g2_GetU8x8(&u8g2_right)) gpio_set_level((gpio_num_t)LCD_RIGHT_CS, arg_int);
            break;
        default:
            return 0;
    }
    return 1;
}

// --- FUNCIONES AUXILIARES ---

void init_can() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
        ESP_LOGI(TAG, "Driver CAN instalado");
    } else {
        ESP_LOGE(TAG, "Error instalando driver CAN");
        return;
    }

    if (twai_start() == ESP_OK) {
        ESP_LOGI(TAG, "Driver CAN iniciado");
    } else {
        ESP_LOGE(TAG, "Error iniciando driver CAN");
    }
}

// --- SISTEMA DE ALARMA DUAL ---
void trigger_alarm(bool active) {
    if (!active) {
        gpio_set_level(BUZZER_LEFT, 0);
        gpio_set_level(BUZZER_RIGHT, 0);
        return;
    }

    // Patrón rítmico: 100ms ON, 100ms OFF, 100ms ON, 500ms OFF
    int64_t now = esp_timer_get_time() / 1000;
    int64_t cycle = now % 800; // Ciclo total 800ms
    
    bool beep = (cycle < 100) || (cycle > 200 && cycle < 300);
    
    gpio_set_level(BUZZER_LEFT, beep ? 1 : 0);
    gpio_set_level(BUZZER_RIGHT, beep ? 1 : 0);
}

// --- RENDERIZADO PANTALLA IZQUIERDA (OPERATIVA) ---
void drawLeftScreen() {
    u8g2_FirstPage(&u8g2_left);
    do {
        // Si hay error crítico de conexión, mostrar aviso (accediendo al modelo de datos)
        if (!g_hmiData.isConnected) {
            u8g2_SetFont(&u8g2_left, u8g2_font_ncenB10_tr);
            u8g2_DrawStr(&u8g2_left, 10, 35, "SIN CONEXION");
            u8g2_DrawFrame(&u8g2_left, 0, 0, 128, 64);
            continue;
        }

        // Prioridad 1.5: Aviso de ciclo de freno (parpadeo gestionado en la tarea de UI)
        if (g_hmiData.machineState.waitingBrakeCycle && g_warningIsVisible) {
            u8g2_SetFont(&u8g2_left, u8g2_font_ncenB10_tr);
            u8g2_DrawStr(&u8g2_left, 20, 35, "CICLAR FRENO");
            u8g2_DrawFrame(&u8g2_left, 0, 0, 128, 64);
            continue;
        }

        // 1. Barra de Potencia (PWM)
        u8g2_DrawFrame(&u8g2_left, 10, 10, 108, 12);
        int barWidth = (g_hmiData.machineState.joystickPWM * 104) / 255;
        u8g2_DrawBox(&u8g2_left, 12, 12, barWidth, 8);
        
        // 2. Indicador de Marcha (F/N/R)
        u8g2_SetFont(&u8g2_left, u8g2_font_ncenB14_tr);
        const char* gear = "N";
        if (g_hmiData.machineState.machineMoving) {
            gear = "A"; // "A" de Avance
        }
        u8g2_DrawStr(&u8g2_left, 58, 45, gear);

        // 3. Estado de Bloqueo / Freno
        u8g2_SetFont(&u8g2_left, u8g2_font_6x10_mf);
        if (g_hmiData.machineState.neutralLockout && g_warningIsVisible) {
            u8g2_DrawStr(&u8g2_left, 35, 60, "! CANDADO !");
        } else if (!g_hmiData.machineState.brakeReleased) { // Muestra (P) si el freno NO está liberado
            u8g2_DrawStr(&u8g2_left, 45, 60, "( P )");
        }

        // 4. Icono de Mantenimiento
        if (g_hmiData.machineState.serviceOilReq || g_hmiData.machineState.serviceValveReq) {
            u8g2_SetFont(&u8g2_left, u8g2_font_open_iconic_embedded_1x_t);
            u8g2_DrawGlyph(&u8g2_left, 5, 15, 0x49); // Wrench icon
        }

    } while (u8g2_NextPage(&u8g2_left));
}

// --- RENDERIZADO DEL MENÚ DE SERVICIO ---
void drawServiceMenu() {
    // Título común para el menú
    u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
    u8g2_DrawStr(&u8g2_right, 2, 10, "--- MENU SERVICIO ---");
    u8g2_DrawHLine(&u8g2_right, 0, 12, 128);

    // Paginación
    char page_buf[20]; // Increased buffer to satisfy -Wformat-truncation
    snprintf(page_buf, sizeof(page_buf), "Pag %d/6", g_ui.servicePage + 1);
    u8g2_DrawStr(&u8g2_right, 90, 10, page_buf);

    if (g_ui.servicePage == PAGE_INPUTS) {
        u8g2_DrawStr(&u8g2_right, 5, 22, "Joystick (Raw ADC):");
        
        // Valor numérico
        char raw_val_buf[10];
        snprintf(raw_val_buf, sizeof(raw_val_buf), "%d", g_hmiData.diagData.joystickRaw);
        u8g2_DrawStr(&u8g2_right, 5, 38, raw_val_buf);

        // Barra gráfica
        u8g2_DrawFrame(&u8g2_right, 5, 42, 118, 10);
        int barWidth = (g_hmiData.diagData.joystickRaw * 114) / 4095;
        u8g2_DrawBox(&u8g2_right, 7, 44, barWidth, 6);

        // Otros sensores
        char sensor_buf[32];
        snprintf(sensor_buf, sizeof(sensor_buf), "Corriente: %d mA", g_hmiData.diagData.solenoid_mA);
        u8g2_DrawStr(&u8g2_right, 5, 55, sensor_buf);
        snprintf(sensor_buf, sizeof(sensor_buf), "Voltaje: %.2f V", g_hmiData.diagData.battery_mV / 1000.0f);
        u8g2_DrawStr(&u8g2_right, 5, 61, sensor_buf);
        snprintf(sensor_buf, sizeof(sensor_buf), "Temp: %.1f C", g_hmiData.diagData.temp_c10 / 10.0f);
        u8g2_DrawStr(&u8g2_right, 70, 61, sensor_buf);
    } else if (g_ui.servicePage == PAGE_LOGS) {
        u8g2_DrawStr(&u8g2_right, 5, 25, "Ultimos 5 Errores:");
        for (int i = 0; i < 5; i++) {
            char log_buf[32];
            if (g_hmiData.errorLog[i].code == 0 && g_hmiData.errorLog[i].hours < 0.01) {
                 snprintf(log_buf, sizeof(log_buf), "%d: ---", i+1);
            } else {
                 snprintf(log_buf, sizeof(log_buf), "%d: E%d @ %.1fH", i+1, g_hmiData.errorLog[i].code, g_hmiData.errorLog[i].hours);
            }
            u8g2_DrawStr(&u8g2_right, 5, 38 + (i * 5), log_buf);
        }
    } else if (g_ui.servicePage == PAGE_EVENTS) {
        u8g2_DrawStr(&u8g2_right, 5, 25, "Ultimos Eventos:");
        for (int i = 0; i < 4; i++) { // Show 4 events at a time
            char event_buf[32];
            int log_idx = g_ui.eventLogOffset + i;
            if (g_hmiData.eventLog[log_idx].timestamp > 0) {
                snprintf(event_buf, sizeof(event_buf), "[%.1f] %s", g_hmiData.eventLog[log_idx].timestamp, eventTypeToString((EventType)g_hmiData.eventLog[log_idx].type));
                u8g2_DrawStr(&u8g2_right, 5, 38 + (i * 6), event_buf);
            }
        }
    } else if (g_ui.servicePage == PAGE_CALIBRATION) {
        u8g2_DrawStr(&u8g2_right, 5, 22, "Asistente de Calibracion");
        char raw_buf[32];
        snprintf(raw_buf, sizeof(raw_buf), "Valor Actual: %d", g_hmiData.diagData.joystickRaw);
        u8g2_DrawStr(&u8g2_right, 5, 35, raw_buf);

        const char* instruction = "";
        switch(g_ui.calibState) {
            case CAL_IDLE:
                instruction = "Click para iniciar";
                break;
            case CAL_WAIT_CENTER:
                instruction = "Centrar Joystick y Click";
                break;
            case CAL_WAIT_MIN:
                instruction = "Mover a MIN y Click";
                break;
            case CAL_WAIT_MAX:
                instruction = "Mover a MAX y Click";
                break;
            case CAL_SAVING:
                instruction = "Guardando... Reiniciando";
                break;
            case CAL_SUMMARY:
                // This state doesn't show a single instruction line, handled below
                break;
            case CAL_CONFIRM_SAVE:
                instruction = "MANTENGA PRESIONADO";
                break;
        }
        if (g_ui.calibState == CAL_SUMMARY) {
            u8g2_DrawStr(&u8g2_right, 5, 45, "Confirmar y Guardar?");
            u8g2_SetFont(&u8g2_right, u8g2_font_5x7_mf);
            u8g2_DrawStr(&u8g2_right, 5, 60, "Click: OK | Click Largo: Cancelar");
        } else if (g_calibState == CAL_CONFIRM_SAVE) {
            u8g2_DrawStr(&u8g2_right, 5, 55, instruction);
            // Barra de progreso para la confirmación
            int64_t press_duration = esp_timer_get_time() - g_encRBtnPressTime;
            if (press_duration < 0) press_duration = 0;
            int bar_width = (press_duration * 100) / 3000000; // Barra de 100px para 3s
            if (bar_width > 100) bar_width = 100;
            u8g2_DrawFrame(&u8g2_right, 14, 42, 102, 10);
            u8g2_DrawBox(&u8g2_right, 15, 43, bar_width, 8);
        } else {
            u8g2_DrawStr(&u8g2_right, 5, 55, instruction);
        }
    } else if (g_ui.servicePage == PAGE_CONFIG) {
        u8g2_DrawStr(&u8g2_right, 5, 25, "CONFIGURACION");
        u8g2_DrawStr(&u8g2_right, 10, 40, "> Cambiar PIN");
    } else if (g_ui.servicePage == PAGE_AI_CONFIG) {
        u8g2_DrawStr(&u8g2_right, 5, 25, "MANTENIMIENTO PREDICTIVO");
        const char* status = AnomalyDetector::instance().isEnabled() ? "ACTIVADO" : "DESACTIVADO";
        char buf[40];
        snprintf(buf, sizeof(buf), "> Monitor IA: [%s]", status);
        u8g2_DrawStr(&u8g2_right, 10, 40, buf);
    }
}

// --- RENDERIZADO DE PANTALLA DE INGRESO DE PIN ---
void drawPinEntryScreen() {
    u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
    u8g2_DrawStr(&u8g2_right, (128 - u8g2_GetStrWidth(&u8g2_right, "INGRESAR PIN"))/2, 15, "INGRESAR PIN");

    u8g2_SetFont(&u8g2_right, u8g2_font_ncenB10_tr);
    int start_x = (128 - (6 * 12)) / 2;
    for (int i = 0; i < 6; i++) {
        char digit_buf[2] = { g_ui.enteredPin[i], '\0' };
        u8g2_DrawStr(&u8g2_right, start_x + (i * 12), 40, digit_buf);
        if (i == g_ui.pinDigitIndex) {
            u8g2_DrawFrame(&u8g2_right, start_x + (i * 12) - 2, 28, 12, 14);
        }
    }
    u8g2_SetFont(&u8g2_right, u8g2_font_5x7_mf);
    u8g2_DrawStr(&u8g2_right, 5, 60, "Girar: Cambiar | Click: Siguiente");
}

// --- RENDERIZADO PANTALLA DERECHA (DIAGNÓSTICO) ---
void drawRightScreen() {
    u8g2_FirstPage(&u8g2_right);
    do {
        if (g_ui.state == UI_PIN_ENTRY) {
            drawPinEntryScreen();
            continue;
        } else if (g_ui.state == UI_WAITING_AUTH) {
            u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
            u8g2_DrawStr(&u8g2_right, (128-u8g2_GetStrWidth(&u8g2_right, "Autenticando..."))/2, 35, "Autenticando...");
            continue;
        } else if (g_ui.state == UI_SERVICE_MENU) {
            drawServiceMenu();
            continue;
        }

        // Mostrar mensaje temporal si existe
        if (g_ui.state == UI_TEMP_MESSAGE && esp_timer_get_time() < g_ui.tempMessageEndTime) {
            u8g2_SetFont(&u8g2_right, u8g2_font_ncenB10_tr);
            u8g2_DrawStr(&u8g2_right, (128 - u8g2_GetStrWidth(&u8g2_right, g_ui.tempMessage))/2, 35, g_ui.tempMessage);
            u8g2_DrawFrame(&u8g2_right, 0, 0, 128, 64);
            continue;
        } else if (g_ui.state == UI_TEMP_MESSAGE) {
            g_ui.state = UI_DASHBOARD; // Timeout
            g_ui.redrawRequired = true;
            // continue to draw dashboard
        }

        // Prioridad 1: Error de Conexión
        if (!g_hmiData.isConnected) {
            u8g2_SetFont(&u8g2_right, u8g2_font_ncenB10_tr);
            u8g2_DrawStr(&u8g2_right, 10, 35, "SIN CONEXION");
            u8g2_DrawFrame(&u8g2_right, 0, 0, 128, 64);
            continue;
        }

        // Prioridad 2: Errores Críticos de ECU
        if (g_hmiData.errorCode != 0 || g_hmiData.isEcuFrozen) {
            u8g2_SetFont(&u8g2_right, u8g2_font_ncenB10_tr);
            const char* title = "ERROR CRITICO";
            const char* msg = "DESCONOCIDO";

            if (g_hmiData.isEcuFrozen) msg = "ECU CONGELADA";
            else if (g_hmiData.errorCode == 1) msg = "FALLA ADC";
            else if (g_hmiData.errorCode == 2) msg = "SOBRECORRIENTE";
            else if (g_hmiData.errorCode == 3) msg = "E-STOP ACTIVO";

            u8g2_DrawStr(&u8g2_right, (128 - u8g2_GetStrWidth(&u8g2_right, title))/2, 20, title);
            u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
            u8g2_DrawStr(&u8g2_right, (128 - u8g2_GetStrWidth(&u8g2_right, msg))/2, 45, msg);
            
            // Marco parpadeante
            u8g2_DrawFrame(&u8g2_right, 0, 0, 128, 64);
            continue;
        }

        // Priority 2.5: Predictive Maintenance Alert
        AnomalyStatus anomaly = AnomalyDetector::instance().getAlertStatus();
        if (anomaly != AnomalyStatus::OK) {
            u8g2_SetFont(&u8g2_right, u8g2_font_open_iconic_all_2x_t);
            u8g2_DrawGlyph(&u8g2_right, 5, 20, 0x102); // Brain icon
            u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
            const char* anomaly_msg = "ANOMALIA DETECTADA";
            if (anomaly == AnomalyStatus::WARNING_WEAR) { // Alerta Amarilla
                anomaly_msg = "Revisar Válvula";
            } else if (anomaly == AnomalyStatus::WARNING_UNSTABLE) { // Alerta Amarilla
                anomaly_msg = "Válvula Inestable";
            }
            u8g2_DrawStr(&u8g2_right, 30, 18, anomaly_msg);
            // Do not continue, let it draw over the normal screen
        }

        // Prioridad 3: Información de Salud (Normal)
        u8g2_SetFont(&u8g2_right, u8g2_font_6x10_mf);
        char buf[32];
        // Valores de Batería y Temp son placeholders por ahora
        snprintf(buf, sizeof(buf), "Batería: %.2f V", g_hmiData.diagData.battery_mV / 1000.0f); 
        u8g2_DrawStr(&u8g2_right, 5, 15, buf);
        snprintf(buf, sizeof(buf), "Horómetro: %.1f H", g_hmiData.engineHours);
        u8g2_DrawStr(&u8g2_right, 5, 30, buf);
        
        if (g_hmiData.machineState.hydFilterClogged) u8g2_DrawStr(&u8g2_right, 5, 50, "ALERTA: FILTRO HID");
        if (g_hmiData.machineState.airFilterClogged) u8g2_DrawStr(&u8g2_right, 5, 60, "ALERTA: FILTRO AIRE");

    } while (u8g2_NextPage(&u8g2_right));
}

void requestLogError(uint8_t index) {
    if (index > 4) return;
    twai_message_t message;
    message.identifier = 0x200;
    message.data_length_code = 1;
    message.data[0] = index;
    twai_transmit(&message, 0);
}

void sendCalibCommand(uint8_t cmd) {
    twai_message_t message;
    message.identifier = 0x205;
    message.data_length_code = 1;
    message.data[0] = (uint8_t)cmd;
    twai_transmit(&message, 0);
}

void sendAuthRequest() {
    twai_message_t message;
    message.identifier = 0x210; // Auth Request
    message.data_length_code = 6;
    memcpy(message.data, g_ui.enteredPin, 6);
    twai_transmit(&message, 0);
}

void sendPinChangeRequest() {
    twai_message_t message;
    message.identifier = 0x207;
    message.data_length_code = 8;
    uint32_t old_p = atol(g_ui.oldPin);
    uint32_t new_p = atol(g_ui.newPin); // Corregido
    memcpy(&message.data[0], &old_p, 4);
    memcpy(&message.data[4], &new_p, 4);
    twai_transmit(&message, 0);
}

void can_rx_task(void *pvParameters) {
    twai_message_t message;
    static uint8_t lastLifeCounter = 0xFF;
    static int frozenCount = 0;
    // static int validFrameCount = 0;
    static int64_t lastCanMsgTime = 0;

    while (1) {
        if (twai_receive(&message, pdMS_TO_TICKS(100)) == ESP_OK) {
            lastCanMsgTime = esp_timer_get_time();
            if (xSemaphoreTake(g_dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_hmiData.isConnected = true;

                if (message.identifier == CAN_ID_ECU_STATUS && message.data_length_code >= 8) {
                    uint8_t lifeCounter = message.data[2] & 0x0F;
                    if (lifeCounter == lastLifeCounter) {
                        if (++frozenCount >= 5) g_hmiData.isEcuFrozen = true;
                    } else {
                        frozenCount = 0;
                        g_hmiData.isEcuFrozen = false;
                        lastLifeCounter = lifeCounter;
                    }

                    g_hmiData.machineState.waitingBrakeCycle = (message.data[0] & (1 << 0)) != 0;
                    g_hmiData.machineState.machineMoving = (message.data[0] & (1 << 1)) != 0;
                    g_hmiData.machineState.brakeReleased = (message.data[0] & (1 << 4)) != 0;
                    g_hmiData.machineState.neutralLockout = (message.data[0] & (1 << 7)) != 0;
                    g_hmiData.machineState.joystickPWM = message.data[1];
                    g_hmiData.errorCode = (message.data[2] >> 4) & 0x0F;
                    memcpy(&g_hmiData.engineHours, &message.data[3], sizeof(float));
                    uint8_t serviceByte = message.data[7];
                    g_hmiData.machineState.serviceOilReq = (serviceByte & (1 << 0)) != 0;
                    g_hmiData.machineState.serviceValveReq = (serviceByte & (1 << 1)) != 0;

                } else if (message.identifier == CAN_ID_ECU_DEBUG && message.data_length_code >= 8) {
                    g_hmiData.diagData.joystickRaw = message.data[0] | (message.data[1] << 8);
                    g_hmiData.diagData.solenoid_mA = message.data[2] | (message.data[3] << 8);
                    g_hmiData.diagData.battery_mV = message.data[4] | (message.data[5] << 8);
                    g_hmiData.diagData.temp_c10 = message.data[6] | (message.data[7] << 8);

    // Feed the new sample to the anomaly detector
    AnomalyDetector::instance().feedData(g_hmiData.diagData.solenoid_mA, g_hmiData.diagData.temp_c10 / 10.0f);

                } else if (message.identifier == CAN_ID_ECU_ERR_RESP && message.data_length_code >= 6) {
                    uint8_t index = message.data[0];
                    if (index < 5) {
                        g_hmiData.errorLog[index].code = message.data[1];
                        memcpy(&g_hmiData.errorLog[index].hours, &message.data[2], sizeof(float));
                    }
                } else if (message.identifier == CAN_ID_ECU_EVENT_RESP && message.data_length_code >= 8) {
                    uint8_t index = message.data[0];
                    if (index < 20) {
                        g_hmiData.eventLog[index].type = message.data[1];
                        memcpy(&g_hmiData.eventLog[index].timestamp, &message.data[3], sizeof(float));
                    }
                } else if (message.identifier == CAN_ID_ECU_AUTH_RESP && message.data_length_code >= 1) {
                    if (g_ui.state == UI_WAITING_AUTH) {
                        bool success = (message.data[0] == 0x01);
                        if (success) {
                            g_ui.state = UI_SERVICE_MENU;
                            for (int i = 0; i < 5; i++) requestLogError(i);
                        } else {
                            strncpy(g_ui.tempMessage, "ACCESO DENEGADO", sizeof(g_ui.tempMessage)-1);
                            g_ui.tempMessageEndTime = esp_timer_get_time() + 2000000;
                            g_ui.state = UI_TEMP_MESSAGE;
                        }
                    } else if (g_ui.state == UI_PIN_CHANGE_CONFIRM) {
                        if (message.data[0] == 0x01) {
                            g_ui.state = UI_DASHBOARD;
                        } else {
                            strncpy(g_ui.tempMessage, "ACCESO DENEGADO", sizeof(g_ui.tempMessage)-1);
                            g_ui.tempMessageEndTime = esp_timer_get_time() + 2000000;
                            g_ui.state = UI_TEMP_MESSAGE;
                        }
                    }
                }
                g_ui.redrawRequired = true;
                xSemaphoreGive(g_dataMutex);
            }
        } else {
            // Handle timeout
            if ((esp_timer_get_time() - lastCanMsgTime) > CAN_TIMEOUT_US) {
                if (xSemaphoreTake(g_dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    g_hmiData.isConnected = false;
                    g_hmiData.isEcuFrozen = false;
                    g_ui.redrawRequired = true;
                    xSemaphoreGive(g_dataMutex);
                }
            }
        }
    }
}

void anomaly_check_task(void *pvParameters) {
    while (1) {
        // Run checks every 2 seconds
        vTaskDelay(pdMS_TO_TICKS(2000));
        
        // Perform heavy calculations
        AnomalyDetector::instance().process();
    }
}

// --- TAREA PRINCIPAL ---
extern "C" void app_main(void) {
    ESP_LOGI(TAG, "Iniciando Pantalla Hypac (ESP-IDF)...");

    // Crear Mutex para proteger el modelo de datos
    g_dataMutex = xSemaphoreCreateMutex();

    // Configurar Buzzers
    gpio_reset_pin(BUZZER_LEFT); gpio_set_direction(BUZZER_LEFT, GPIO_MODE_OUTPUT);
    gpio_reset_pin(BUZZER_RIGHT); gpio_set_direction(BUZZER_RIGHT, GPIO_MODE_OUTPUT);
    
    // Configurar Encoders (Entradas)
    gpio_config_t enc_conf = {};
    enc_conf.mode = GPIO_MODE_INPUT;
    enc_conf.pin_bit_mask = (1ULL<<ENC_L_A)|(1ULL<<ENC_L_B)|(1ULL<<ENC_L_BTN)|
                            (1ULL<<ENC_R_A)|(1ULL<<ENC_R_B)|(1ULL<<ENC_R_BTN);
    enc_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&enc_conf);

    // --- INICIALIZACIÓN U8G2 (C API) ---
    // 1. Pantalla Izquierda - Usar el callback de byte correcto para SPI
    u8g2_Setup_st7920_s_128x64_f(&u8g2_left, U8G2_R0, u8x8_byte_st7920_sw_spi, u8x8_gpio_and_delay);
    u8g2_InitDisplay(&u8g2_left);
    u8g2_SetPowerSave(&u8g2_left, 0);

    // 2. Pantalla Derecha - Usar el callback de byte correcto para SPI
    u8g2_Setup_st7920_s_128x64_f(&u8g2_right, U8G2_R0, u8x8_byte_st7920_sw_spi, u8x8_gpio_and_delay);
    u8g2_InitDisplay(&u8g2_right);
    u8g2_SetPowerSave(&u8g2_right, 0);

    // Mostrar Logo en ambas (Secuencial)
    u8g2_ClearBuffer(&u8g2_left);
    u8g2_DrawXBM(&u8g2_left, (128-company_logo_width)/2, 0, company_logo_width, company_logo_height, company_logo_bits);
    u8g2_SendBuffer(&u8g2_left);
    
    u8g2_ClearBuffer(&u8g2_right);
    u8g2_SetFont(&u8g2_right, u8g2_font_ncenB10_tr);
    u8g2_DrawStr(&u8g2_right, 10, 35, "INICIANDO SISTEMA");
    u8g2_SendBuffer(&u8g2_right);
    
    vTaskDelay(pdMS_TO_TICKS(2000));

    // Iniciar CAN
    init_can();

    // Initialize Anomaly Detector (after NVS)
    AnomalyDetector::instance().begin();

    // Crear Tarea de recepción CAN
    xTaskCreate(can_rx_task, "can_rx", 4096, NULL, 10, NULL);
    xTaskCreate(anomaly_check_task, "ai_check", 4096, NULL, 3, NULL); // New task, low priority

    // Variables locales para la tarea de UI
    uint8_t encRBtnState = 0; // 0=released, 1=pressed, 2=held
    // g_encRBtnPressTime es ahora una variable global
    int64_t lastBlinkTime = 0;
    int8_t encR_last = 0; // Variable local para el detector de encoder
    int8_t encR_val = 0;

    while (1) {
        // 1. Gestión de Menú de Servicio (Encoder Derecho)
        bool btn_pressed = (gpio_get_level(ENC_R_BTN) == 0); // Asumiendo Pull-up, presionado = 0
        if (btn_pressed && encRBtnState == 0) { // Evento de presión
            encRBtnState = 1;
            g_encRBtnPressTime = esp_timer_get_time();
        } else if (!btn_pressed && encRBtnState == 1) { // Evento de liberación (short press)
            encRBtnState = 0;
            if (g_ui.state == UI_PIN_ENTRY) {
                g_ui.pinDigitIndex++;
                if (g_ui.pinDigitIndex >= 6) {
                    sendAuthRequest();
                    g_ui.state = UI_WAITING_AUTH;
                    g_ui.pinDigitIndex = 0;
                    strncpy(g_ui.enteredPin, "000000", sizeof(g_ui.enteredPin));
                }
                g_ui.redrawRequired = true;
            } else if (g_ui.state == UI_PIN_CHANGE_OLD || g_ui.state == UI_PIN_CHANGE_NEW) {
                g_ui.pinDigitIndex++;
                if (g_ui.pinDigitIndex >= 6) {
                    if (g_ui.state == UI_PIN_CHANGE_OLD) {
                        strncpy(g_ui.oldPin, g_ui.enteredPin, 7);
                        g_ui.state = UI_PIN_CHANGE_NEW;
                    } else { // UI_PIN_CHANGE_NEW
                        strncpy(g_ui.newPin, g_ui.enteredPin, 7);
                        g_ui.state = UI_PIN_CHANGE_CONFIRM;
                        sendPinChangeRequest();
                    }
                    g_ui.pinDigitIndex = 0;
                    strncpy(g_ui.enteredPin, "000000", sizeof(g_ui.enteredPin));
                }
                g_ui.redrawRequired = true;
            } else if (g_ui.state == UI_SERVICE_MENU && g_ui.servicePage == PAGE_CONFIG) {
                g_ui.state = UI_PIN_CHANGE_OLD;
                g_ui.redrawRequired = true;
            } else if (g_ui.state == UI_SERVICE_MENU && g_ui.servicePage == PAGE_AI_CONFIG) {
                AnomalyDetector::instance().setEnabled(!AnomalyDetector::instance().isEnabled());
                g_ui.redrawRequired = true;
            } else if (g_ui.state == UI_SERVICE_MENU && g_ui.servicePage == PAGE_CALIBRATION) {
                switch(g_ui.calibState) {
                    case CAL_IDLE:        sendCalibCommand(CMD_ENTER_CALIB); g_calibState = CAL_WAIT_CENTER;   break;
                    case CAL_WAIT_CENTER: sendCalibCommand(CMD_CAPTURE_CENTER); g_calibState = CAL_WAIT_MIN;      break;
                    case CAL_WAIT_MIN:    sendCalibCommand(CMD_CAPTURE_MIN); g_calibState = CAL_WAIT_MAX;      break;
                    case CAL_WAIT_MAX:    sendCalibCommand(CMD_CAPTURE_MAX); g_calibState = CAL_SUMMARY;       break;
                    case CAL_SUMMARY:     g_calibState = CAL_CONFIRM_SAVE;                          break;
                    default: break;
                }
                g_ui.redrawRequired = true;
            }
        } else if (!btn_pressed && encRBtnState == 2) { // Liberación tras long-press
            encRBtnState = 0;
        }

        // Chequeo de Long-press
        if (encRBtnState == 1 && (esp_timer_get_time() - g_encRBtnPressTime > 2000000)) {
            encRBtnState = 2; // Estado "held" para evitar re-trigger
            
            if (g_ui.state == UI_DASHBOARD || g_ui.state == UI_TEMP_MESSAGE || g_ui.state == UI_WAITING_AUTH) {
                // Safety Interlock
                if (g_hmiData.machineState.machineMoving || g_hmiData.machineState.brakeReleased) {
                    strncpy(g_ui.tempMessage, "DETENER MAQUINA", sizeof(g_ui.tempMessage)-1);
                    g_ui.tempMessageEndTime = esp_timer_get_time() + 2000000; // show for 2s
                    g_ui.state = UI_TEMP_MESSAGE;
                } else {
                    g_ui.state = UI_PIN_ENTRY;
                    g_ui.pinDigitIndex = 0;
                    strncpy(g_ui.enteredPin, "000000", sizeof(g_ui.enteredPin));
                }
            } else { // Cancel / Exit from any service or pin entry state
                g_ui.state = UI_DASHBOARD;
                if (g_calibState != CAL_IDLE) {
                    sendCalibCommand(CMD_EXIT_CALIB); // Exit calibration mode on ECU
                    g_calibState = CAL_IDLE;
                }
            }
            g_ui.redrawRequired = true;
        }

        // Long press for SAVE confirmation
        if (g_calibState == CAL_CONFIRM_SAVE && btn_pressed) {
            if (encRBtnState == 1 && esp_timer_get_time() - g_encRBtnPressTime > 3000000) { // 3 seconds
                sendCalibCommand(CMD_SAVE_CALIB); // CMD_SAVE
                g_calibState = CAL_SAVING;
            }
            g_ui.redrawRequired = true;
        }

        // 5. Navegación del Menú (Encoder Turn)
        uint8_t enc_a = gpio_get_level(ENC_R_A);
        uint8_t enc_b = gpio_get_level(ENC_R_B);
        int8_t current_enc = (enc_a << 1) | enc_b;
        int8_t diff = encR_last - current_enc;
        if (diff & 1) { // bit 0 changed
            encR_last = current_enc;
            encR_val += (diff & 2) - 1; // bit 1 changed, +1 or -1
        }

        if (encR_val > 1) { // Clockwise
            if (g_ui.state == UI_SERVICE_MENU) { 
                if (g_ui.servicePage == PAGE_EVENTS) { g_ui.eventLogOffset = (g_ui.eventLogOffset + 1) % 17; requestLogError(g_ui.eventLogOffset+3); }
                else { g_ui.servicePage = (ServicePage)((g_ui.servicePage + 1) % 6); }
                g_ui.redrawRequired = true; 
            } else if (g_ui.state == UI_PIN_ENTRY || g_ui.state == UI_PIN_CHANGE_OLD || g_ui.state == UI_PIN_CHANGE_NEW) {
                g_ui.enteredPin[g_ui.pinDigitIndex] = (g_ui.enteredPin[g_ui.pinDigitIndex] - '0' + 1) % 10 + '0';
                g_ui.redrawRequired = true;
            }
            encR_val = 0;
        } else if (encR_val < -1) { // Counter-clockwise
            if (g_ui.state == UI_SERVICE_MENU) { 
                if (g_ui.servicePage == PAGE_EVENTS) { g_ui.eventLogOffset = (g_ui.eventLogOffset + 17 - 1) % 17; }
                else { g_ui.servicePage = (ServicePage)((g_ui.servicePage + 6 - 1) % 6); }
                g_ui.redrawRequired = true; 
            } else if (g_ui.state == UI_PIN_ENTRY || g_ui.state == UI_PIN_CHANGE_OLD || g_ui.state == UI_PIN_CHANGE_NEW) {
                g_ui.enteredPin[g_ui.pinDigitIndex] = (g_ui.enteredPin[g_ui.pinDigitIndex] - '0' + 9) % 10 + '0';
                g_ui.redrawRequired = true;
            }
            encR_val = 0;
        }

        // 3. Parpadeo de Alertas Amarillas (No bloqueante)
        bool is_warning_active = g_hmiData.machineState.neutralLockout || g_hmiData.machineState.waitingBrakeCycle;
        if (is_warning_active) {
            int64_t now_ms = esp_timer_get_time() / 1000;
            if (now_ms - lastBlinkTime > BLINK_INTERVAL) {
                lastBlinkTime = now_ms;
                g_warningIsVisible = !g_warningIsVisible;
                g_ui.redrawRequired = true;
            }
        } else {
            g_warningIsVisible = true; // Asegurarse que sea visible si no hay alerta
        }

        // 2. Actualizar Pantalla si es necesario
        if (xSemaphoreTake(g_dataMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (g_ui.redrawRequired) {
                // Gestión de Alarmas (Buzzers)
                bool alarmActive = !g_hmiData.isConnected || g_hmiData.isEcuFrozen || (g_hmiData.errorCode != 0);
                trigger_alarm(alarmActive);

                drawLeftScreen();
                drawRightScreen();
                g_ui.redrawRequired = false;
            }
            xSemaphoreGive(g_dataMutex);
        }

        // Pequeño delay para evitar Watchdog
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}