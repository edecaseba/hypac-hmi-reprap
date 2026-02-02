#include "SystemUI.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "definitions.h"

static const char *TAG = "SystemUI";

// --- HAL para u8g2 (portado de hidraulica_pantalla_hypac_idf/main/main.cpp) ---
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
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_DATA, 0x0f8, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 0, NULL);
            u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_GPIO_SPI_CLOCK, 1, NULL);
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

uint8_t u8x8_gpio_and_delay_esp32(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr) {
    switch(msg) {
        case U8X8_MSG_GPIO_AND_DELAY_INIT:
            gpio_set_direction((gpio_num_t)PIN_LCD_SCL, GPIO_MODE_OUTPUT);
            gpio_set_direction((gpio_num_t)PIN_LCD_SDA, GPIO_MODE_OUTPUT);
            gpio_set_direction((gpio_num_t)PIN_LCD_CS, GPIO_MODE_OUTPUT);
            break;
        case U8X8_MSG_DELAY_NANO: break;
        case U8X8_MSG_DELAY_10MICRO: esp_rom_delay_us(10 * arg_int); break;
        case U8X8_MSG_DELAY_100NANO: esp_rom_delay_us(1); break;
        case U8X8_MSG_DELAY_MILLI: vTaskDelay(pdMS_TO_TICKS(arg_int)); break;
        case U8X8_MSG_GPIO_SPI_CLOCK: gpio_set_level((gpio_num_t)PIN_LCD_SCL, arg_int); break;
        case U8X8_MSG_GPIO_SPI_DATA: gpio_set_level((gpio_num_t)PIN_LCD_SDA, arg_int); break;
        case U8X8_MSG_GPIO_CS: gpio_set_level((gpio_num_t)PIN_LCD_CS, arg_int); break;
        default: return 0;
    }
    return 1;
}

// --- Definición de la estructura del Menú ---

MenuItem run_group_items[] = {
    {"RPM", nullptr, nullptr, 0, &SystemUI::noAction},
    {"VPM", nullptr, nullptr, 0, &SystemUI::noAction},
    {"VOLTAJES", nullptr, nullptr, 0, &SystemUI::noAction},
};

MenuItem inputs_group_items[] = {
    {"FRENO", nullptr, nullptr, 0, &SystemUI::noAction},
    {"NEUTRAL", nullptr, nullptr, 0, &SystemUI::noAction},
    {"VIBRACION", nullptr, nullptr, 0, &SystemUI::noAction},
};

MenuItem calibration_group_items[] = {
    {"LALS", nullptr, nullptr, 0, &SystemUI::noAction},
    {"HALS", nullptr, nullptr, 0, &SystemUI::noAction},
    {"RAMPAS", nullptr, nullptr, 0, &SystemUI::noAction},
};

MenuItem main_menu_items[] = {
    {"GRUPO RUN", nullptr, run_group_items, sizeof(run_group_items)/sizeof(MenuItem), &SystemUI::enterRunGroup},
    {"GRUPO INPUTS", nullptr, inputs_group_items, sizeof(inputs_group_items)/sizeof(MenuItem), &SystemUI::enterInputsGroup},
    {"GRUPO CALIBRATION", nullptr, calibration_group_items, sizeof(calibration_group_items)/sizeof(MenuItem), &SystemUI::enterCalibrationGroup},
};

MenuItem main_menu_root = {"MAIN", nullptr, main_menu_items, sizeof(main_menu_items)/sizeof(MenuItem), nullptr};

SystemUI::SystemUI(u8g2_t* left, u8g2_t* right) 
    : is_updating_ota(false), _u8g2_left(left), _u8g2_right(right), _encoder_queue(nullptr), 
      _current_menu(&main_menu_root), _current_selection(0), _redraw_required(true) {
    // Link parents
    for(uint8_t i=0; i<main_menu_root.child_count; ++i) main_menu_root.children[i].parent = &main_menu_root;
    for(uint8_t i=0; i<run_group_items[0].parent->child_count; ++i) run_group_items[i].parent = &main_menu_items[0];
    for(uint8_t i=0; i<inputs_group_items[0].parent->child_count; ++i) inputs_group_items[i].parent = &main_menu_items[1];
    for(uint8_t i=0; i<calibration_group_items[0].parent->child_count; ++i) calibration_group_items[i].parent = &main_menu_items[2];
}

void SystemUI::init() {
    // La inicialización de u8g2 se hace en main.cpp
    ESP_LOGI(TAG, "SystemUI inicializado.");
    showSplashScreen();
}

void SystemUI::setEncoderQueue(QueueHandle_t queue) {
    _encoder_queue = queue;
}

void SystemUI::showSplashScreen() {
    // Placeholder para el logo
    u8g2_ClearBuffer(_u8g2_left);
    u8g2_SetFont(_u8g2_left, u8g2_font_unifont_t_75);
    u8g2_DrawGlyph(_u8g2_left, 48, 50, 'S'); // 'S' como placeholder
    u8g2_SendBuffer(_u8g2_left);

    u8g2_ClearBuffer(_u8g2_right);
    u8g2_SetFont(_u8g2_right, u8g2_font_ncenB10_tr);
    u8g2_DrawStr(_u8g2_right, (128 - u8g2_GetStrWidth(_u8g2_right, "HYPAC CONTROL"))/2, 15, "HYPAC CONTROL");
    u8g2_DrawHLine(_u8g2_right, 10, 22, 108);
    u8g2_SetFont(_u8g2_right, u8g2_font_6x10_tf);
    u8g2_DrawStr(_u8g2_right, (128 - u8g2_GetStrWidth(_u8g2_right, "HW & SW POWERED BY"))/2, 38, "HW & SW POWERED BY");
    u8g2_DrawStr(_u8g2_right, (128 - u8g2_GetStrWidth(_u8g2_right, "SEBASTIAN BARRIERA"))/2, 52, "SEBASTIAN BARRIERA");
    u8g2_SendBuffer(_u8g2_right);

    vTaskDelay(pdMS_TO_TICKS(3000));
    _redraw_required = true;
}

void SystemUI::drawMenu() {
    u8g2_ClearBuffer(_u8g2_right);
    u8g2_SetFont(_u8g2_right, u8g2_font_6x12_tf);

    if (_current_menu) {
        for (int i = 0; i < _current_menu->child_count; i++) {
            if (i == _current_selection) {
                u8g2_DrawBox(_u8g2_right, 0, i * 13, 128, 13);
                u8g2_SetDrawColor(_u8g2_right, 0); // Texto invertido
                u8g2_DrawStr(_u8g2_right, 2, (i + 1) * 13 - 2, _current_menu->children[i].name);
                u8g2_SetDrawColor(_u8g2_right, 1);
            } else {
                u8g2_DrawStr(_u8g2_right, 2, (i + 1) * 13 - 2, _current_menu->children[i].name);
            }
        }
    }
    u8g2_SendBuffer(_u8g2_right);
}

void SystemUI::draw() {
    if (is_updating_ota.load()) {
        u8g2_ClearBuffer(_u8g2_left);
        u8g2_SetFont(_u8g2_left, u8g2_font_ncenB10_tr);
        u8g2_DrawStr(_u8g2_left, 5, 35, "UPDATING...");
        u8g2_SendBuffer(_u8g2_left);
        return; // No dibujar nada más
    }

    if (_redraw_required) {
        drawMenu();
        _redraw_required = false;
    }
}

void SystemUI::processInput(EncoderEvent event) {
    if (!_current_menu) return;

    switch (event) {
        case ENCODER_TURN_CW:
            _current_selection = (_current_selection + 1) % _current_menu->child_count;
            _redraw_required = true;
            break;
        case ENCODER_TURN_CCW:
            _current_selection = (_current_selection - 1 + _current_menu->child_count) % _current_menu->child_count;
            _redraw_required = true;
            break;
        case ENCODER_CLICK_SHORT:
            if (_current_menu->children[_current_selection].action) {
                _current_menu->children[_current_selection].action(this);
            }
            _redraw_required = true;
            break;
        case ENCODER_CLICK_LONG:
            if (_current_menu->parent) {
                _current_menu = _current_menu->parent;
                _current_selection = 0;
            }
            _redraw_required = true;
            break;
    }
}

void SystemUI::run() {
    EncoderEvent event;
    while (1) {
        if (xQueueReceive(_encoder_queue, &event, pdMS_TO_TICKS(100))) {
            processInput(event);
        }
        draw();
        vTaskDelay(pdMS_TO_TICKS(20)); // Baja prioridad
    }
}

// --- Menu Actions ---
void SystemUI::enterRunGroup(SystemUI* ui) { ui->_current_menu = &ui->_current_menu->children[ui->_current_selection]; ui->_current_selection = 0; }
void SystemUI::enterInputsGroup(SystemUI* ui) { ui->_current_menu = &ui->_current_menu->children[ui->_current_selection]; ui->_current_selection = 0; }
void SystemUI::enterCalibrationGroup(SystemUI* ui) { ui->_current_menu = &ui->_current_menu->children[ui->_current_selection]; ui->_current_selection = 0; }
void SystemUI::noAction(SystemUI* ui) { /* Placeholder */ }