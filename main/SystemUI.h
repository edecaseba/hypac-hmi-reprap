#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "u8g2.h"
#include <atomic>

// Forward declaration
class SystemUI;

struct MenuItem {
    const char* name;
    MenuItem* parent;
    MenuItem* children;
    uint8_t child_count;
    void (*action)(SystemUI* ui);
};

enum EncoderEvent {
    ENCODER_TURN_CW,
    ENCODER_TURN_CCW,
    ENCODER_CLICK_SHORT,
    ENCODER_CLICK_LONG
};

class SystemUI {
public:
    SystemUI(u8g2_t* left, u8g2_t* right);
    void init();
    void run(); // Main task loop
    void setEncoderQueue(QueueHandle_t queue);

    // Shared state for UI updates
    std::atomic<bool> is_updating_ota;

    // Menu action functions
    static void enterRunGroup(SystemUI* ui);
    static void enterInputsGroup(SystemUI* ui);
    static void enterCalibrationGroup(SystemUI* ui);
    static void noAction(SystemUI* ui);

private:
    void showSplashScreen();
    void draw();
    void drawMenu();
    void processInput(EncoderEvent event);

    u8g2_t* _u8g2_left;
    u8g2_t* _u8g2_right;
    QueueHandle_t _encoder_queue;

    MenuItem* _current_menu;
    int _current_selection;
    bool _redraw_required;
};