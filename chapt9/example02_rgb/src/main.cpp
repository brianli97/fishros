#include <Arduino.h>

constexpr uint8_t RGB_PIN = 48;
constexpr uint8_t LED_INTENSITY = 30;
constexpr uint8_t RAINBOW_COLORS[][3] = {
    {LED_INTENSITY, 0, 0},                 // 红
    {LED_INTENSITY, LED_INTENSITY / 2, 0}, // 橙
    {LED_INTENSITY, LED_INTENSITY, 0},     // 黄
    {0, LED_INTENSITY, 0},                 // 绿
    {0, LED_INTENSITY, LED_INTENSITY},     // 青
    {0, 0, LED_INTENSITY},                 // 蓝
    {LED_INTENSITY, 0, LED_INTENSITY},     // 紫
};

void setup() {
    neopixelWrite(RGB_PIN, 0, 0, 0);
}

void loop() {
    for (const auto &color : RAINBOW_COLORS) {
        neopixelWrite(RGB_PIN, color[0], color[1], color[2]);
        delay(1000);
        neopixelWrite(RGB_PIN, 0, 0, 0);
        delay(1000);
    }
}
