#ifndef OLED_APP_H_
#define OLED_APP_H_

#include "bsp_system.h"

void oled_app_data_task(void);   // ??????
void oled_app_oled_task(void);   // ??????

extern float oled_jy61p_acc_x;
extern float oled_jy61p_acc_y;
extern float oled_jy61p_acc_z;
extern float oled_jy61p_gyro_x;
extern float oled_jy61p_gyro_y;
extern float oled_jy61p_gyro_z;
extern float oled_jy61p_roll;
extern float oled_jy61p_pitch;
extern float oled_jy61p_yaw;
extern float oled_jy61p_yaw_acc;

#endif
