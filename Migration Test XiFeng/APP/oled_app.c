#include "oled_app.h"

float oled_left_speed = 0.0f;
float oled_right_speed = 0.0f;
int oled_left_count = 0;
int oled_right_count = 0;
unsigned char oled_digtal = 0;

float oled_jy61p_acc_x = 0.0f;
float oled_jy61p_acc_y = 0.0f;
float oled_jy61p_acc_z = 0.0f;
float oled_jy61p_gyro_x = 0.0f;
float oled_jy61p_gyro_y = 0.0f;
float oled_jy61p_gyro_z = 0.0f;
float oled_jy61p_roll = 0.0f;
float oled_jy61p_pitch = 0.0f;
float oled_jy61p_yaw = 0.0f;

void OledSprintf(uint8_t x, uint8_t y, const char* format, ...) {
    char buffer[32];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    OLED_PrintASCIIString(x, y, buffer, &afont8x6, OLED_COLOR_NORMAL);
}

void oled_app_data_task(void)
{
    oled_left_speed = left_encoder.speed_cm_s;
    oled_right_speed = right_encoder.speed_cm_s;
    oled_left_count = left_encoder.count;
    oled_right_count = right_encoder.count;
    oled_digtal = Digtal;
}

void oled_app_oled_task(void)
{
    OLED_NewFrame();
    OledSprintf(0, 0,  "L:%.2f", oled_left_speed);
    OledSprintf(0, 10, "R:%.2f", oled_right_speed);
    OledSprintf(80, 0, "LC:%d", oled_left_count);
    OledSprintf(80, 10, "RC:%d", oled_right_count);
		OledSprintf(80, 20, "Count:%d", ff_count);
	  OledSprintf(0, 20, "YawA:%d", (int)oled_jy61p_yaw_acc);
    OledSprintf(0, 30, "GW %d-%d-%d-%d-%d-%d-%d-%d",
        (oled_digtal>>0)&0x01, (oled_digtal>>1)&0x01, (oled_digtal>>2)&0x01, (oled_digtal>>3)&0x01,
        (oled_digtal>>4)&0x01, (oled_digtal>>5)&0x01, (oled_digtal>>6)&0x01, (oled_digtal>>7)&0x01);
    OLED_ShowFrame();
}
