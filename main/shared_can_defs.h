#pragma once
#include <stdint.h>

// --- IDs de Mensajes CAN ---
#define CAN_ID_ECU_STATUS       0x100 // Trama principal de estado de la ECU -> HMI
#define CAN_ID_ECU_DEBUG        0x110 // Trama de depuración de sensores -> HMI

#define CAN_ID_HMI_ERR_REQ      0x200 // HMI -> ECU para pedir log de errores
#define CAN_ID_ECU_ERR_RESP     0x201 // ECU -> HMI respuesta de log de errores

#define CAN_ID_HMI_EVENT_REQ    0x202 // HMI -> ECU para pedir log de eventos
#define CAN_ID_ECU_EVENT_RESP   0x203 // ECU -> HMI respuesta de log de eventos
#define CAN_ID_HMI_EVENT_BATCH  0x204 // HMI -> ECU para pedir múltiples eventos

#define CAN_ID_HMI_CALIB_CMD    0x205 // HMI -> ECU comandos de calibración
#define CAN_ID_HMI_PIN_CHANGE   0x207 // HMI -> ECU para cambiar PIN de servicio

#define CAN_ID_HMI_AUTH_REQ     0x210 // HMI -> ECU para autenticar con PIN
#define CAN_ID_ECU_AUTH_RESP    0x211 // ECU -> HMI respuesta de autenticación

// --- Estructuras de Datos del Payload ---

// Estructura para CAN_ID_ECU_STATUS (8 bytes)
#pragma pack(push, 1)
struct StatusCANPayload {
    uint8_t status_byte_1; // Bitfield: waitingBrake, machineMoving, speedHigh, vibeActive, brakeReleased, etc.
    uint8_t joystick_pwm;  // 0-255
    uint8_t status_byte_2; // Bitfield: lifeCounter (4 bits), errorCode (4 bits)
    float   engine_hours;  // 4 bytes
    uint8_t service_byte;  // Bitfield: serviceOilReq, serviceValveReq
};
#pragma pack(pop)

// Estructura para CAN_ID_ECU_DEBUG (8 bytes)
#pragma pack(push, 1)
struct DebugCANPayload {
    uint16_t joystick_raw;
    uint16_t solenoid_current_mA;
    uint16_t battery_mV;
    int16_t  temp_c10;
};
#pragma pack(pop)

// Comandos de calibración para CAN_ID_HMI_CALIB_CMD
enum CalibCommand : uint8_t {
    CMD_ENTER_CALIB = 0x01,
    CMD_CAPTURE_MIN = 0x02,
    CMD_CAPTURE_CENTER = 0x03,
    CMD_CAPTURE_MAX = 0x04,
    CMD_SAVE_CALIB = 0x05,
    CMD_EXIT_CALIB = 0x06,
};