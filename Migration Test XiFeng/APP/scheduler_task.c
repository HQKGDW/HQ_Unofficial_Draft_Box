#include "scheduler_task.h"

unsigned char ff_count = 0;
unsigned char output_ff_flag = 0;
unsigned char input_ff_flag = 0;
unsigned char system_mode = 4;//1~4 对应4道题目
unsigned char Circle_Count = 0;//圈数计数器
unsigned int output_timer500ms = 0;

//TIM2中断服务函数（1ms中断）
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance != htim2.Instance) return;
	
	/* 出圈触发器 */
	if(Digtal != 0x00)
	{
		output_ff_flag = 1;
		if(++output_timer500ms >= 500) output_timer500ms = 500;
	}
	else if(output_ff_flag == 1 && output_timer500ms == 500)
	{
		output_ff_flag = output_timer500ms = 0;
		Car_State_Update();
	}
	
	/* 入圈触发器 */
	if(Digtal == 0x00)
	{
		input_ff_flag = 1;
		if(++output_timer500ms >= 500) output_timer500ms = 500;
	}
	else if(input_ff_flag == 1 && output_timer500ms == 500)
	{
		input_ff_flag = output_timer500ms = 0;
		Car_State_Update();
	}
}

void Car_State_Update(void)
{
	ff_count++;
	
	switch(system_mode)
	{
	  case 1:
		if(ff_count == 1)
		{
			pid_running = 0;
			Motor_Stop(&left_motor);
      Motor_Stop(&right_motor);
		}
		break;
		case 2:
			if(ff_count == 1)
				pid_control_mode = 1;
			else if(ff_count == 2)
			{
				pid_control_mode = 0;
				pid_set_target(&pid_angle, -180);
			}
			else if(ff_count == 3)
				pid_control_mode = 1;
			else if(ff_count == 4)
			{
				pid_running = 0;
				Motor_Stop(&left_motor);
				Motor_Stop(&right_motor);
			}
		break;
			case 3:
			if(ff_count == 1)
				pid_control_mode = 1;
			else if(ff_count == 2)
			{
				pid_control_mode = 0;
				pid_set_target(&pid_angle, 259);
			}
			else if(ff_count == 3)
				pid_control_mode = 1;
			else if(ff_count == 4)
			{
				pid_running = 0;
				Motor_Stop(&left_motor);
				Motor_Stop(&right_motor);
			}
		break;
		case 4:
			if(ff_count == 1)
				pid_control_mode = 1;
			else if(ff_count == 2)
			{
				pid_control_mode = 0;
				pid_set_target(&pid_angle, 255 + (2 * Circle_Count));
			}
			else if(ff_count == 3)
				pid_control_mode = 1;
			else if(ff_count == 4)
			{
				pid_control_mode = 0;
				pid_set_target(&pid_angle, 0 + (5 * Circle_Count));
				ff_count = 0;
				if(++Circle_Count >= 4)
				{
					pid_running = 0;
					Motor_Stop(&left_motor);
					Motor_Stop(&right_motor);
				}
			}
		break;
	}
	
	pid_reset(&pid_angle);//重置角度环历史误差
	pid_reset(&pid_line);//重置循迹环历史误差
}
