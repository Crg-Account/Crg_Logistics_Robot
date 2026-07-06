/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"
#include "CAN_receive.h"
#include "pid.h"
#include "stdio.h"
#include "stdlib.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
pid_type_def motor_pid_1;//引入pid参数
pid_type_def motor_pid_2;
pid_type_def motor_pid_3;
pid_type_def motor_pid_4;
pid_type_def motor_pid_5;
pid_type_def motor_pid_6;

const motor_measure_t  *motor_data_1;//引入电机1参数
const motor_measure_t  *motor_data_2;
const motor_measure_t  *motor_data_3;
const motor_measure_t  *motor_data_4;
const motor_measure_t  *motor_data_5;
const motor_measure_t  *motor_data_6;

volatile int set_speed_1=0;//预计期望值
volatile int set_speed_2=0;
int set_speed_3=0;
int set_speed_4=0;
int set_speed_5=0;
int set_speed_6=0;

const fp32 PID_1[3]={3.6,1.2,2.8};//小旋转
const fp32 PID_2[3]={17.5,7.5,8.5};
//const fp32 PID_3[3]={19.4,0.5,14};//右手
//const fp32 PID_4[3]={20.2,0.5,15};//左手
//const fp32 PID_5[3]={24.6,6.9,3.8};//底盘右边
//const fp32 PID_6[3]={30,6.5,0};//底盘左边

const fp32 PID_3[3]={17.5,7.5,8.5};//伸缩SS
const fp32 PID_4[3]={12.5,1.5,5.8};//旋转XZ
const fp32 PID_5[3]={24.6,6.9,3.8};//底盘右边
const fp32 PID_6[3]={30,6.5,0};//底盘左边

 fp32 out_1=0;//pid计算值
 fp32 out_2=0;
 fp32 out_3=0;
 fp32 out_4=0;
 fp32 out_5=0;
 fp32 out_6=0;

float a1=0;
float a2=0;
float a3=0;//位移积累
float a4=0;


int s1=0;//横移
int s2=0;//上升下降
int s3=0;//旋转
int s4=0;//底盘

volatile int HY_flag=0;
volatile int SS_flag=0;//电机flag
volatile int XZ_flag=0;
volatile int DP_flag=0;

int speed_1=0;
int speed_2=0;//电机位移和速度传参
int s_1;

int speed_3=0;
int s_2;

int speed_4=0;
int s_3;

int speed_5=0;
int speed_6=0;
int s_4;

int okc=0;
int lock=0;
int cola=0;

unsigned char R;
int uart_flag=1;

float T=0;
float S=0;

int bj_t_flag=1;
int bj_s_flag=1;

int w_1=1;//六个位置可乐存在情况  1存在，0不存在
int w_2=1;
int w_3=1;
int w_4=1;
int w_5=1;
int w_6=1;

int ci=0; //判断乐扣位置

uint8_t opk[]="hhhh";
uint8_t pkq[2];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
fp32 get_out_1(void);
fp32 get_out_2(void);
fp32 get_out_3(void);
fp32 get_out_4(void);
fp32 get_out_5(void);
fp32 get_out_6(void);
fp32 get_out(void);
void HY_action(int speeed_1,int speed_2,int s);//横移运动动作
void SS_action(int speeed_1,int s);//伸缩运动动作
void XZ_action(int speeed_1,int s);//旋转运动动作
void DP_action(int speeed_1,int speed_2,int s);//底盘电机运动

/***********************************************三环位移速度flag传参**********************************/
void XXZ(int a,int b,int s);//横移运动动作
void SS(int a,int s);//伸缩运动动作
void XZ(int a,int s);//旋转运动动作
void DP(int a,int b,int s);//底盘电机运动
/*****************************************步进***************************************************************/
void BJ_XZ(int f,float j);//步进旋转部分
void BJ_SS(int f,float j);//步进伸缩部分
void BJ_TF(int f,float j);//步进推放部分
/*******************************************舵机************************************************************/
void Servo1_action(int Servo1_angle);
/**************************************气泵*****************************************************************/
void In(void);
void Out(void);
void Relax(void);
/*********************************拾取**********************************************************/
void Get_Lock(void);//拾取乐扣

void Get_Cola(void );//拾取可乐

/******************************放置**************************************************************/
void Lay_Lock(void);//一个乐扣
void Lay_Cola(void);//可乐放置
/****************************寻找**********************************************/
void Action_start();//初始位置调整
void Action_1_lock(void);//位置一是乐扣
void Action_1_cola(void);//位置一是可乐
void Action_2_lock(void);//位置二是乐扣
void Action_2_cola(void);//位置二是可乐
void Action_3_lock(void);//位置三是乐扣
void Action_3_cola(void);//位置三是可乐
void Action_4_lock(void);//位置四是乐扣
void Action_4_cola(void);//位置四是可乐
void Action_5_lock(void);//位置五是乐扣
void Action_5_cola(void);//位置五是可乐
void Action_6_lock(void);//位置六是乐扣
void Action_6_cola(void);//位置六是可乐
/*******************************************************************/
void Lay_choice(void);//放置盒子高度选择
void Get_choice(void);//放完盒子到摄像高度选择
/*************************运输************************************************/
void part_1(void);//第一部分
void part_2(void);//第二部分
void part_3(void);//第三部分
/**********************************************************************************/
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_CAN2_Init();
  MX_UART4_Init();
  MX_TIM2_Init();
  MX_TIM1_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  can_filter_init();
  HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_2);
   HAL_TIM_Base_Start_IT(&htim2);//3508定时器中断
   HAL_TIM_Base_Start_IT(&htim1);
   HAL_UART_Receive_IT(&huart4,&R,1);//摄像头中断
  Relax();
//  HAL_UART_Transmit_IT(&huart4,(uint8_t*)RxBuffer,10);
  HAL_Delay(10);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
//  char Tx_buffer[4] = {1,2,3,4};
  while (1)
  {
//	HAL_UART_Transmit(&huart4,(unsigned char*)Tx_buffer,1,HAL_MAX_DELAY);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

//***********************.
//Relax();
//HAL_Delay(1500);
//Find_start();//平移方向，高度，角度，前进，平移
//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_1_cola();
//}
//else{
//lock++;
//Action_1_lock();
//}

//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_2_cola();
//}
//else{
//lock++;
//Action_2_lock();
//}
//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_3_cola();
//}
//else{
//lock++;
//Action_3_lock();
//}
//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_4_cola();
//}
//else{
//lock++;
//Action_4_lock();
//}
//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_5_cola();
//}
//else{
//lock++;
//Action_5_lock();
//}
//printf("S");
//while(uart_flag);
//uart_flag=1;
//if(R=='K'){
//cola++;
//Action_6_cola();
//}
//else{
//lock++;
//Action_6_lock();}
//*******************************************************
//SS(1000,30);
//BJ_SS(0,30);
//HAL_Delay(5000);
//while(bj_t_flag);
//XXZ(800,0,10);
//DP(-1500,-1500,150);
//HAL_Delay(1000);
//while(abs((int)a1)<=s_1);
//////while(abs((int)a2)<=s_2);
//HAL_Delay(5000);
//BJ_TF(0,5);
//XZ(-400,93); 
////while(abs((int)a3)<=s_3);
//BJ_SS(1,40);
//HAL_Delay(15000);
//Relax();
//HAL_Delay(10000);
//Servo1_action(500);
//HAL_Delay(2000);
//Servo1_action(2500);
//HAL_Delay(2000);
//DP(1000,1000,249);
//a1=0;
//XXZ(800,800,170);
//while(abs((int)a1)<=s_1);
//HAL_Delay(5000);
//a1=0;
//XXZ(-800,-800,170);
//while(abs((int)a1)<=s_1);
////HAL_Delay(5000);
//SS(-1500,10);//正回
//34间隙
//183来180回
//a3=0;
//XZ(-400,35);
//while(abs((int)a3)<=s_3);
//HAL_Delay(4000);
//a3=0;
//XZ(-400,35);
//while(abs((int)a3)<=s_3);
//HAL_Delay(4000);
//XZ(-400,35);
//while(abs((int)a3)<=s_3);
//HAL_Delay(4000);
//a3=0;
//XZ(-400,35);
//while(abs((int)a3)<=s_3);
//HAL_Delay(4000);
//a3=0;
//XZ(400,107);
//while(abs((int)a3)<=s_3);
//bj_s_flag=1;
//BJ_SS(1,34);//现在位置76
//while(bj_s_flag);
//a1=0;
//XXZ(-800,0,170);
//while(abs((int)a1)<=s_1);
//a2=0;
//SS(500,7);
//bj_s_flag=1;
//BJ_SS(1,38);
//while(bj_s_flag);
//a2=0;
//SS(-500,7);
//while(abs((int)a2)<=s_2);
//Servo1_action(2500);
//HAL_Delay(1000);
//bj_s_flag=1;
//a1=0;
//BJ_SS(0,34);//现在位置76
//HAL_Delay(50000);
//XXZ(800,0,170);
//while(bj_s_flag);
//a2=0;
//SS(1000,25);
//while(abs((int)a2)<=s_2);
//Servo1_action(800);
//HAL_Delay(1000);
//a2=0;
//SS(-1500,25);
//while(abs((int)a2)<=s_2);
//Action_2_cola();
//HAL_Delay(5000);
//// 

//cola=1;
//Action_1_cola();
//cola=2;
//Action_2_cola();
//cola=3;
//Action_3_cola();
//HAL_Delay(50000);
//Action_start();
//lock=1;
//Action_1_lock();
//lock=2;
//Action_2_lock();
//lock=3;
//Action_3_lock();

// bj_s_flag=1;
// BJ_SS(1,25);
// while(bj_s_flag);
// In();
// HAL_Delay(500);
// bj_s_flag=1;
// BJ_SS(0,33);//位置48
// while(bj_s_flag);
// a2=0;
// SS(2000,33);
// while(abs((int)a2)<=s_2);
// Relax();
//HAL_Delay(1000);
//a2=0; 
// SS(-2000,35);
// while(abs((int)a2)<=s_2);
//if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_11)==GPIO_PIN_RESET)
//{BJ_TF(0,2);
//}
//else if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_11)==GPIO_PIN_SET)
//	{
//HAL_TIM_PWM_Stop_IT(&htim10, TIM_CHANNEL_1);		// 停止输出PWM
//HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_RESET);
//		}
//	
//if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_12)==GPIO_PIN_RESET)
//{
//BJ_TF(1,2);
//}
//else if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_11)==GPIO_PIN_SET)
//	{
//HAL_TIM_PWM_Stop_IT(&htim10, TIM_CHANNEL_1);		// 停止输出PWM
//HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_RESET);
//		}

//if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_13)==GPIO_PIN_RESET)
//{
//HAL_Delay(10);
//	if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_13)==GPIO_PIN_RESET)
//		{
// bj_s_flag=1;
// BJ_SS(0,1);//位置48
// while(bj_s_flag);
//		}
//	while(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_13)==GPIO_PIN_SET);
//}

//if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_14)==GPIO_PIN_RESET)
//{
//HAL_Delay(10);
//	if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_14)==GPIO_PIN_RESET)
//		{
// bj_s_flag=1;
// BJ_SS(1,1);//位置48
// while(bj_s_flag);
//		}
//	while(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_14)==GPIO_PIN_SET);
//}

//if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_15)==GPIO_PIN_RESET)
//{
//HAL_Delay(10);
//	if(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_15)==GPIO_PIN_RESET)
//		{
// bj_s_flag=1;
// BJ_SS(1,38);//位置48
// while(bj_s_flag);
//		}
//	while(HAL_GPIO_ReadPin(GPIOF,GPIO_PIN_15)==GPIO_PIN_SET);
//}

//if(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_0)==GPIO_PIN_RESET)
//{
//HAL_Delay(10);
//	if(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_0)==GPIO_PIN_RESET)
//		{

//		}
//	while(HAL_GPIO_ReadPin(GPIOG,GPIO_PIN_0)==GPIO_PIN_SET);
//}
 
// 
//  
// 
// 
//
HAL_UART_Transmit_DMA(&huart4,opk,sizeof(opk));
  HAL_Delay(100);
//CAN_cmd_chassis(1000,2000,500,600);
//a2=0;
//SS(1000,25);
//HAL_Delay(5000);
//BJ_SS(1,76);
//HAL_Delay(20000);
//Action_start();
//part_1();
//part_2();
//HAL_Delay(50000);


  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
fp32 get_out_1(void)//上电机1
{
PID_init(&motor_pid_1,PID_POSITION,PID_1,3000,50);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_1=get_chassis_motor_measure_point(0);//获取电机参数指针
PID_calc(&motor_pid_1,motor_data_1->speed_rpm,set_speed_1);
	out_1=motor_pid_1.out;
	return out_1;
}
fp32 get_out_2(void)//上电机2
{

PID_init(&motor_pid_2,PID_POSITION,PID_2,5000,100);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_2=get_chassis_motor_measure_point(1);//获取电机参数指针
PID_calc(&motor_pid_2,motor_data_2->speed_rpm,set_speed_2);
	out_2=motor_pid_2.out;
	return out_2;
}
fp32 get_out_3(void)//伸缩电机
{

PID_init(&motor_pid_3,PID_POSITION,PID_3,5000,100);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_3=get_chassis_motor_measure_point(2);//获取电机参数指针
PID_calc(&motor_pid_3,motor_data_3->speed_rpm,set_speed_3);
	out_3=motor_pid_3.out;
	return out_3;
}
fp32 get_out_4(void)//旋转电机
{
PID_init(&motor_pid_4,PID_POSITION,PID_4,5000,100);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_4=get_chassis_motor_measure_point(3);//获取电机参数指针
PID_calc(&motor_pid_4,motor_data_4->speed_rpm,set_speed_4);
out_4=motor_pid_4.out;
	return out_4;
}
fp32 get_out_5(void)//下电机1
{
PID_init(&motor_pid_5,PID_POSITION,PID_5,5000,100);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_5=get_yaw_gimbal_motor_measure_point();//获取电机参数指针
PID_calc(&motor_pid_5,motor_data_5->speed_rpm,set_speed_5);
out_5=motor_pid_5.out;
return out_5;
}
fp32  get_out_6(void)//下电机2
{
PID_init(&motor_pid_6,PID_POSITION,PID_6,5000,100);//pid算法结构对象，pid模式，pid参数，最大输出设定，最大积分
motor_data_6=get_pitch_gimbal_motor_measure_point();//获取电机参数指针
PID_calc(&motor_pid_6,motor_data_6->speed_rpm,set_speed_6);
	out_6=motor_pid_6.out;
	return out_6;
}
fp32 get_out(void)
{
    get_out_1();
	get_out_2();
	get_out_3();
	get_out_4();
	get_out_5();
	get_out_6();

}

/*************************************************************电机驱动************************************************************/
void HY_action(int speed_1,int speed_2,int s)//横移
{
set_speed_1=speed_1;//右侧
set_speed_2=-speed_2;//左侧
if(abs((int)a1)<=s_1&&HY_flag==0){
HY_flag=0;
}
else 
{
HY_flag=1;
set_speed_1=0;
set_speed_2=0;
	}
}

void SS_action(int speed_3,int s)//伸缩
{
set_speed_3=speed_3;
	
if(abs((int)a2)<=s_2&&SS_flag==0){
SS_flag=0;
}
else 
{
//	CAN_cmd_gimbal(0,0,0,0)
SS_flag=1;
set_speed_3=0;

}
}

void XZ_action(int speed_4,int s)//旋转
{
if(abs((int)a3)<=s_3&&XZ_flag==0){
XZ_flag=0;
if(s_3-abs((int)a3)<=10&&speed_4<0)
{
set_speed_4=-200;
}
else if(s_3-abs((int)a3)<=10&&speed_4>0)
{
set_speed_4=200;
}
else
{
set_speed_4=speed_4;
}
}
else 
{
//	CAN_cmd_gimbal(0,0,0,0);
XZ_flag=1;
set_speed_4=0;
}
}

void DP_action(int speed_5,int speed_6,int s)//底盘
{
if(abs((int)a4)<=s_4&&DP_flag==0)
	{
DP_flag=0;
if(s_4-abs((int)a4)<=50&&speed_5<0)
{
set_speed_5=-1000;
set_speed_6=1000;
}

else
{set_speed_5=speed_5;//右侧
set_speed_6=-speed_6;//左侧}
}
}
else 
{
//	CAN_cmd_gimbal(0,0,0,0);
DP_flag=1;
set_speed_5=0;
set_speed_6=0;
}
}

/*****************************************************************电机驱动尾端********************************************/
void XXZ(int a,int b,int s)//横移运动动作
{
HY_flag=0;
speed_1=a;
speed_2=b;
s_1=s;
}
void SS(int a,int s)//伸缩运动动作
{
SS_flag=0;
speed_3=a;
s_2=s;
}
void XZ(int a,int s)//旋转运动动作
{
XZ_flag=0;
speed_4=a;
s_3=s;
}
void DP(int a,int b,int s)//底盘电机运动
{
DP_flag=0;
speed_5=a;
speed_6=b;
s_4=s;
}
/********************************************步进电机驱动**********************************************************/
void BJ_TF(int f,float j)//步进推放部分
{
T=j;
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_SET);
HAL_TIM_PWM_Start_IT(&htim10, TIM_CHANNEL_1);
if(f==1)
{
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_1,GPIO_PIN_RESET);
}
if(f==0)
{
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_1,GPIO_PIN_SET);
}
}

  void BJ_SS(int f,float j)//步进伸缩部分
{
S=j;
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_SET);
HAL_TIM_PWM_Start_IT(&htim1, TIM_CHANNEL_2);
if(f==1)
{
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_3,GPIO_PIN_RESET);
}
if(f==0)
{
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_3,GPIO_PIN_SET);
}
}

/***********************************舵机驱动*********************************************************/
//等待重写
void Servo1_action(int Servo1_angle)
{
__HAL_TIM_SET_COMPARE(&htim9,TIM_CHANNEL_1,Servo1_angle);
}
/********************************************************************************************************/
/****************************************************************气泵********************************************************************************************/
  void In()
{
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_RESET);
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);
}
void Out()

{}
  void Relax()
{

HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);

}
#define motorH_k 180/1182342.0
#define motorS_k 40/3143680.0//伸缩
#define motorX_k 360/4701333.0//旋转4755216.0
#define motorD_k 249/18856640.0//底盘
         //**************************************************定时器2************************************************************//
/****************************************************************/
int cnnt=0;
int PWM_num_TF = 0;	// 脉冲数
int PWM_num_SS=0;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
if(htim ->Instance==TIM2)
{ 
/******************************pid***********************************/	
 get_out();//计算

/**************************电机驱动*******************************/	
HY_action(speed_1,speed_2,s_1);//横移
SS_action(speed_3,s_3);//伸缩
XZ_action(speed_4,s_4);//旋转
DP_action(speed_5,speed_6,s_4);//底盘
CAN_cmd_chassis(out_1,out_2,out_3,out_4);
CAN_cmd_gimbal(out_5,out_6,0,0);	
	  
/****************************串口***********************************/
cnnt++;
if(cnnt%100==0)
	{
//printf("路程%d,速度%d\n\r",55, 44);

}
if(cnnt==1000)
{
cnnt=0;
}

/***************************3508系列位置解算*************************************/
a1+=(motor_data_1->speed_rpm)*motorH_k;//小旋转 
a2+=motor_data_3->speed_rpm*motorS_k;//伸缩
a3+=motor_data_4->speed_rpm* motorX_k ;//大旋转
a4+=(motor_data_6->speed_rpm-motor_data_5->speed_rpm)*motorD_k/2;//底盘


}

/***********************************************************************************/
if(htim ->Instance==TIM1)
{
		{
		PWM_num_SS ++;
		if(PWM_num_SS >= 200*S)		// 第200次（一圈）
		{   PWM_num_SS =0;
			 bj_s_flag=0;
			HAL_TIM_PWM_Stop_IT(&htim1, TIM_CHANNEL_2);		// 停止输出PWM
			HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
		}
	
		
	}
}
	if(htim ->Instance==TIM10)	
	{
		{ bj_t_flag=1;
		PWM_num_TF ++;
		if(PWM_num_TF >= 200*T)		// 第200次（一圈）
		{   PWM_num_TF=0;
			 bj_t_flag=0;
			HAL_TIM_PWM_Stop_IT(&htim10, TIM_CHANNEL_1);		// 停止输出PWM
			HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_RESET);
		}
	}	

}

}
/**********************************定时器结尾*************************************/

/******************************************************动作******************************************************/
void Action_start()//初始位置调整
{
bj_s_flag=1;
a3=a4=0;
BJ_SS(0,40);
HAL_Delay(500);
XZ(-400,89);
DP(500,500,21);
while(abs((int)a3)<=s_3);
while(bj_s_flag);
}
/*************************************拾取**************************************************************/
void Get_Lock(void)
{	
bj_s_flag=1;
a2=0;
 BJ_SS(1,26.5);
SS(1000,1);
 while(bj_s_flag);
 In();
 HAL_Delay(1000);
bj_s_flag=1;
a2=0;
a1=0;
  BJ_SS(0,26.5);
	SS(-1000,1);
	HAL_Delay(200);
	XXZ(800,0,87);
 while(bj_s_flag);	
}

void Get_Cola(void)
{
a2=0;
SS(1000,5);
bj_s_flag=1;
BJ_SS(1,40);
while(bj_s_flag);
a2=0;
Servo1_action(2500);
HAL_Delay(1000); 
}
/**************************放置********************************************************************************/
 void Lay_Lock(void)
{
	if(lock==1)
	{
 a2=0;
 SS(1200,32);
 while(abs((int)a2)<=s_2);
HAL_Delay(1000);
Relax();
HAL_Delay(1000);
a2=0;
SS(-1200,32);
while(abs((int)a2)<=s_2);}
else
{
 a2=0;
 SS(1200,32);
 while(abs((int)a2)<=s_2);
HAL_Delay(1000);
Relax();
HAL_Delay(1000);
a2=0;
SS(-1200,32);
while(abs((int)a2)<=s_2);}
}

void Lay_Cola(void)
{
if(cola==1)
{
a1=0;
a2=0;
SS(1000,32);
XXZ(800,0,2);
while(abs((int)a2)<=s_2);
Servo1_action(800);
HAL_Delay(1000);
a2=0;
SS(-1500,24);
HAL_Delay(800);
a1=0;
XXZ(-800,0,2);
while(abs((int)a2)<=s_2);
}
else if(cola==2)
{
	
a2=0;
SS(1000,21);
a1=0;
XXZ(800,0,2);
while(abs((int)a2)<=s_2);
Servo1_action(800);
HAL_Delay(1000);
a2=0; 
SS(-1500,14);
HAL_Delay(800);
a1=0;
XXZ(-800,0,2);
while(abs((int)a2)<=s_2);

//a2=0;
//SS(1000,19);+
//while(abs((int)a2)<=s_2);
//a1=0;
//XXZ(-800,0,20);
//while(abs((int)a1)<=s_1);
//Servo1_action(800);
//HAL_Delay(1000);
//a2=0;
//SS(-1500,19);
//HAL_Delay(1000);
//a1=0;
//XXZ(800,0,20);
//while(abs((int)a1)<=s_1);
//while(abs((int)a2)<=s_2);
}
else if(cola==3)
{
	part_3();
//a2=0;
//SS(1000,19);
//while(abs((int)a2)<=s_2);
//a1=0;
//XXZ(800,0,20);
//while(ab s((int)a1)<=s_1);
//Servo1_action(800);
//HAL_Delay(1000);
//a2=0;
//SS(-1500,18);
//HAL_Delay(1000);
//a1=0;
//XXZ(-800,0,20);
//while(abs((int)a1)<=s_1);
//while(abs((int)a2)<=s_2);
}
}
/*****************************************************************************************************************/
void Action_1_lock(void)//位置一是乐扣
{
	//取
w_1=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
Lay_choice();
while(bj_s_flag);
    //放
Lay_Lock();
    //寻
a3=0;
XZ(-400,35);
Get_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
}


void Action_1_cola(void)//位置一是可乐
{
	//找
if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
	bj_s_flag=1;
BJ_SS(1,34);//现在位置76
while(bj_s_flag);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	//拿
Get_Cola();
	//回
bj_s_flag=1;
a1=0;
a2=0;
BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
SS(-1000,12);
while(bj_s_flag);
HAL_Delay(10);
	//放
Lay_Cola();
}
void Action_2_lock(void)//位置二是乐扣
{
//取
w_2=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
a3=0;
XZ(400,35);
Lay_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
    //放
Lay_Lock();
    //寻
a3=0;
XZ(-400,72);
Get_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
}
void Action_2_cola(void)//位置二是可乐
{
	//找
if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
a3=0;
bj_s_flag=1;
BJ_SS(1,35);//现在位置76
XZ(-400,34);
while(bj_s_flag);
while(abs((int)a3)<=s_3);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	
	//拿
Get_Cola();
	
   //回
bj_s_flag=1;
a1=0;
a3=0;
a2=0;

BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
XZ(400,34);
SS(-1000,12);
while(bj_s_flag);
HAL_Delay(10);
   //放
   Lay_Cola();
}

void Action_3_lock(void)//位置三是乐扣
{
//取
w_3=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
a3=0;
XZ(400,72);
Lay_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
    //放
Lay_Lock();
	
    if(lock<3)
	{//寻
a3=0;
XZ(-400,109);
Get_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);}
}
void Action_3_cola(void)//位置三是可乐
{
//找
if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
a3=0;
bj_s_flag=1;
BJ_SS(1,34);//现在位置76
XZ(-400,71);
while(bj_s_flag);
while(abs((int)a3)<=s_3);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	
	//拿
Get_Cola();
	
   //回
bj_s_flag=1;
a1=0;
a3=0;
a2=0;
SS(-1000,12);
BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
XZ(400,71);
while(bj_s_flag);
HAL_Delay(10);
   Lay_Cola();
}

void Action_4_lock(void)//位置四是乐扣
{
//取
w_4=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
a3=0;
XZ(400,109);
Lay_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
    //放
Lay_Lock();
    
	if(lock<3)
	{
		//寻
a3=0;
XZ(-400,146);
Get_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);}
}

void Action_4_cola(void)//位置四是可乐
{
//找
if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
a3=0;
bj_s_flag=1;
BJ_SS(1,34);//现在位置76
XZ(-400,107);
while(bj_s_flag);
while(abs((int)a3)<=s_3);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	
	//拿
Get_Cola();
	
   //回
bj_s_flag=1;
a1=0;
a3=0;
a2=0;
SS(-1000,12);
BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
XZ(400,107);
while(bj_s_flag);
HAL_Delay(10);
   Lay_Cola();
}

void Action_5_lock(void)//位置五是乐扣
{
//取
w_5=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
a3=0;
XZ(400,146);
Lay_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
    //放
Lay_Lock();
   if(lock<3)
	{
		//寻
a3=0;
XZ(-400,182);
Get_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);}
}
void Action_5_cola(void)//位置五是可乐
{
//找
if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
a3=0;
bj_s_flag=1;
BJ_SS(1,34);//现在位置76
XZ(-400,146);
while(bj_s_flag);
while(abs((int)a3)<=s_3);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	
	//拿
Get_Cola();
	
   //回
bj_s_flag=1;
a1=0;
a3=0;
a2=0;
SS(-1000,12);
BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
XZ(400,146);
while(bj_s_flag);
HAL_Delay(10);  
   Lay_Cola();
}
void Action_6_lock(void)//位置六是乐扣
{
//取
w_6=0;//位置一可乐消失
Get_Lock();//抓乐扣
    //回
a3=0;
XZ(400,181);
Lay_choice();
while(bj_s_flag);
while(abs((int)a3)<=s_3);
    //放
Lay_Lock();
    //寻
}
void Action_6_cola(void)//位置六是可乐
{
	if(cola==1)
	{
	a1=0;
XXZ(-800,0,88);
while(abs((int)a1)<=s_1);
	}
//找
a3=0;
bj_s_flag=1;
BJ_SS(1,34);//现在位置76
XZ(-400,183);
while(bj_s_flag);
while(abs((int)a3)<=s_3);
a1=0;
XXZ(-800,0,170);
while(abs((int)a1)<=s_1);
	
	//拿
Get_Cola();
	
   //回
bj_s_flag=1;
a1=0;
a3=0;
a2=0;
SS(-1000,12);
BJ_SS(0,74);//现在位置76
XXZ(800,0,170);
XZ(400,182);
while(bj_s_flag);
HAL_Delay(10);
//放  
   Lay_Cola();
}
/***********************************************************************************************************************/
void Lay_choice(void)
{
if(lock==1)//第一个乐扣
{  
bj_s_flag=1;
BJ_SS(0,6);//提升6高度46
}
else if(lock==2)
{
bj_s_flag=1;
BJ_SS(0,21);//提升22高度62
}
else 
{
bj_s_flag=1;
BJ_SS(0,36);//提升38高度78
}
}

void Get_choice(void)
{
if(lock==1)//第一个乐扣
{
bj_s_flag=1;
a1=0;
XXZ(-800,0,87);
BJ_SS(1,6);//提升10高度50
while(abs((int)a3)<=s_3);
while(bj_s_flag);
}
else if(lock==2)
{
bj_s_flag=1;
a1=0;
XXZ(-800,0,87);
BJ_SS(1,21);//提升26高度66
while(bj_s_flag);
}
else 
{
bj_s_flag=1;
a1=0;
XXZ(-800,0,87);
BJ_SS(1,36);//提升42高度88
while(bj_s_flag);
}
}

int fputc(int ch,FILE *f)	
{
HAL_UART_Transmit(&huart4,(uint8_t*)&ch,1,HAL_MAX_DELAY);
	return ch;
}
int fgetc(FILE *f)
{
	uint8_t ch;
HAL_UART_Receive(&huart4,(uint8_t*)&ch,1,HAL_MAX_DELAY);
	return ch;
}

/*****************************************************************动作**********************************************************************/
void part_1(void)//第一部分
{
while(1)
{
if(lock==3)
{
break;
}
else if(lock<3)//继续识别
{
ci++;//位置记录	
/************识别***************/
printf("S");
while(uart_flag);
uart_flag=1;
if(R=='L')//识别到乐扣
{
lock++;//乐扣记录
if(ci==1)
{
Action_1_lock();
}
else if(ci==2)
{
Action_2_lock();
}
else if(ci==3)
{
Action_3_lock();
}
else if(ci==4)
{
Action_4_lock();
}
else if(ci==5)
{
Action_5_lock();
}
else if(ci==6)
{
Action_6_lock();
}
  }

else 
{
a3=0;
XZ(-400,36);
while(abs((int)a3)<=s_3);
}

}
}	
}

void part_2(void)
{
if(w_1==1)//位置一是cola
{
cola++;
Action_1_cola();
HAL_Delay(100);
}
if(w_2==1)//位置二是cola
{cola++;
Action_2_cola();
	HAL_Delay(100);
}
if(w_3==1)
{cola++;
Action_3_cola();
	HAL_Delay(100);
}
if(w_4==1)
{cola++;
Action_4_cola();
	HAL_Delay(100);
}
if(w_5==1)
{cola++;
Action_5_cola();
	HAL_Delay(100);
}
if(w_6==1)
{cola++;
Action_6_cola();
	HAL_Delay(100);
}
}

 void part_3(void)
{
a4=0;
a3=0;
XZ(400,30);
DP(-1200,-1200,276);
while(abs((int)a4)<=s_4);
HAL_Delay(1000);
BJ_TF(1,50);
HAL_Delay(9000);
HAL_TIM_PWM_Stop_IT(&htim10, TIM_CHANNEL_1);		// 停止输出PWM
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_RESET);
BJ_TF(0,50);
 a1=0;
XXZ(400,0,55);
while(abs((int)a1)<=s_1);	
a3=0;
a2=0;
XZ(-200,18);
SS(1000,6);
 while(abs((int)a3)<=s_3);
HAL_Delay(1000);
Servo1_action(500);
HAL_Delay(1000);
a3=0;XZ(400,67);
HAL_Delay(1000);
a4=0;
DP(1500,1500,60);
while(abs((int)a4)<=s_4);	
HAL_TIM_PWM_Stop_IT(&htim10, TIM_CHANNEL_1);		// 停止输出PWM
HAL_GPIO_WritePin(GPIOF,GPIO_PIN_0,GPIO_PIN_RESET);
HAL_Delay(20000);

}
/*********************************拾取**********************************************************/

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)//摄像头串口
{
	if(huart->Instance == UART4)
	{
		
		HAL_UART_Receive_IT(&huart4,&R,1);
		uart_flag=0;
	}

}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
