/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdbool.h>
#include <math.h>

#define MPU9250_ADDR    0xD0 
#define AK8963_ADDR     0x18 

#define WHO_AM_I_REG    0x75
#define PWR_MGMT_1_REG  0x6B
#define SMPLRT_DIV_REG  0x19
#define ACCEL_CONFIG_REG 0x1C
#define GYRO_CONFIG_REG 0x1B
#define ACCEL_XOUT_H_REG 0x3B
#define GYRO_XOUT_H_REG 0x43
#define INT_PIN_CFG_REG 0x37 

#define MAG_RESOLUTION_UT 0.15f
#define AK8963_WHO_AM_I 0x00 
#define AK8963_HXL      0x03 
#define AK8963_CNTL1    0x0A 
#define AK8963_ASAX     0x10 


#define PI 3.142857
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

typedef struct
{
    float prevError;
    float integral;
    float integralMin, integralMax;
    float outputMin, outputMax;
    float derivativeFiltered;
    float alpha;
    float prevOutput;
    float Kp;
    float Ki;
    float Kd;
} PidData;

float limit(float min, float max, float value) 
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

int PID_init(PidData *pd, float Kpv, float Kiv, float Kdv, float outMin, float outMax, float intMin, float intMax, float filtAlpha) 
{
    if(pd == 0) return 1;
    pd->Kp = Kpv;
    pd->Ki= Kiv;
    pd->Kd = Kdv;
    pd->prevError = 0;
    pd->integral = 0;
    pd->integralMin = intMin;
    pd->integralMax = intMax;
    pd->outputMin = outMin;
    pd->outputMax = outMax;
    pd->alpha = (filtAlpha >= 0.0f && filtAlpha <= 1.0f) ? filtAlpha : 0.1f;
    pd->derivativeFiltered = 0;
    pd->prevOutput = 0;
    return 0;
}

float calculate(PidData *pd, float current_value, float setpoint, float dt)
{
    if (dt < 0.001) return pd->prevOutput;

    float error = setpoint - current_value;

    float Pout = pd->Kp * error;

    pd->integral += error * dt;
    pd->integral = limit(pd->integralMin, pd->integralMax, pd->integral);
    float Iout = pd->Ki * pd->integral;

    float derivative = (error - pd->prevError) / dt;
    pd->derivativeFiltered = pd->alpha * pd->derivativeFiltered + (1 - pd->alpha) * derivative;
    float Dout = pd->Kd * pd->derivativeFiltered;

    pd->prevError = error;

    float output = Pout + Iout + Dout;
    output = limit(pd->outputMin, pd->outputMax, output);

    pd->prevOutput = output;
    return -output;
}

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

float pitch;
float yaw;
float roll;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */



typedef struct {
    int16_t Accel_X_RAW;
    int16_t Accel_Y_RAW;
    int16_t Accel_Z_RAW;
    float Ax, Ay, Az;

    int16_t Gyro_X_RAW;
    int16_t Gyro_Y_RAW;
    int16_t Gyro_Z_RAW;
    float Gx, Gy, Gz;
    
    int16_t Mag_X_RAW;
    int16_t Mag_Y_RAW;
    int16_t Mag_Z_RAW;
    float Mx, My, Mz;
    float mag_sens_adj[3]; 
} MPU9250_t;

#define MPU9250_ADDR 0xD0

uint8_t MPU9250_Init(I2C_HandleTypeDef *hi2c, MPU9250_t *MPU9250) {
    uint8_t check;
    uint8_t data;

    HAL_I2C_Mem_Read(hi2c, MPU9250_ADDR, WHO_AM_I_REG, 1, &check, 1, 1000);

    if (check == 0x71) { 

        data = 0; 
        HAL_I2C_Mem_Write(hi2c, MPU9250_ADDR, PWR_MGMT_1_REG, 1, &data, 1, 1000);
        data = 0x07; 
        HAL_I2C_Mem_Write(hi2c, MPU9250_ADDR, SMPLRT_DIV_REG, 1, &data, 1, 1000);
        data = 0x00; 
        HAL_I2C_Mem_Write(hi2c, MPU9250_ADDR, ACCEL_CONFIG_REG, 1, &data, 1, 1000);
        data = 0x00; 
        HAL_I2C_Mem_Write(hi2c, MPU9250_ADDR, GYRO_CONFIG_REG, 1, &data, 1, 1000);

        data = 0x02;
        HAL_I2C_Mem_Write(hi2c, MPU9250_ADDR, INT_PIN_CFG_REG, 1, &data, 1, 1000);
        HAL_Delay(10);

        HAL_I2C_Mem_Read(hi2c, AK8963_ADDR, AK8963_WHO_AM_I, 1, &check, 1, 1000);
        if (check == 0x48) { 
            uint8_t calib_data[3];
            
            data = 0x00;
            HAL_I2C_Mem_Write(hi2c, AK8963_ADDR, AK8963_CNTL1, 1, &data, 1, 1000);
            HAL_Delay(10);
            data = 0x0F; 
            HAL_I2C_Mem_Write(hi2c, AK8963_ADDR, AK8963_CNTL1, 1, &data, 1, 1000);
            HAL_Delay(10);
            
            HAL_I2C_Mem_Read(hi2c, AK8963_ADDR, AK8963_ASAX, 1, calib_data, 3, 1000);

            for(int i=0; i<3; i++) {
                MPU9250->mag_sens_adj[i] = (float)(calib_data[i] - 128)/256.0f + 1.0f;
            }

            data = 0x00;
            HAL_I2C_Mem_Write(hi2c, AK8963_ADDR, AK8963_CNTL1, 1, &data, 1, 1000);
            HAL_Delay(10);

            data = 0x16;
            HAL_I2C_Mem_Write(hi2c, AK8963_ADDR, AK8963_CNTL1, 1, &data, 1, 1000);
            HAL_Delay(10);
            
            return 1; 
        }
    }
    return 0; 
}

void MPU9250_Read_Accel(I2C_HandleTypeDef *hi2c, MPU9250_t *data) {
    uint8_t buffer[6];

    // ????????? 6 ???? ?????? ?????????????
    HAL_I2C_Mem_Read(hi2c, MPU9250_ADDR, ACCEL_XOUT_H_REG, 1, buffer, 6, 1000);

    data->Accel_X_RAW = (int16_t)(buffer[0] << 8 | buffer[1]);
    data->Accel_Y_RAW = (int16_t)(buffer[2] << 8 | buffer[3]);
    data->Accel_Z_RAW = (int16_t)(buffer[4] << 8 | buffer[5]);

    // ???????????? ? g (??? �2g)
    data->Ax = data->Accel_X_RAW / 16384.0;
    data->Ay = data->Accel_Y_RAW / 16384.0;
    data->Az = data->Accel_Z_RAW / 16384.0;
}

void MPU9250_Read_Gyro(I2C_HandleTypeDef *hi2c, MPU9250_t *data) {
    uint8_t buffer[6];

    // ????????? 6 ???? ?????? ?????????
    HAL_I2C_Mem_Read(hi2c, MPU9250_ADDR, 0x43, 1, buffer, 6, 1000);

    data->Gyro_X_RAW = (int16_t)(buffer[0] << 8 | buffer[1]);
    data->Gyro_Y_RAW = (int16_t)(buffer[2] << 8 | buffer[3]);
    data->Gyro_Z_RAW = (int16_t)(buffer[4] << 8 | buffer[5]);

    // ???????????? ? �/? (??? �250�/s)
    data->Gx = data->Gyro_X_RAW / 131.0;
    data->Gy = data->Gyro_Y_RAW / 131.0;
    data->Gz = data->Gyro_Z_RAW / 131.0;
}

void MPU9250_Read_Mag(I2C_HandleTypeDef *hi2c, MPU9250_t *data) {
    uint8_t buffer[7]; // 6 ???? ?????? + 1 ???? ???????

    // ?????? ??????, ?????? ???? ??? ?????? (????????? DRDY ??? ? ???????? ST1)
    uint8_t status;
    HAL_I2C_Mem_Read(hi2c, AK8963_ADDR, 0x02, 1, &status, 1, 100);

    if (status & 0x01) {
        // ????????? 7 ???? ??????, ??????? ? HXL
        // ?????? ???????? ST2 ? ????? ?????????? ???? ?????????? ??????
        HAL_I2C_Mem_Read(hi2c, AK8963_ADDR, AK8963_HXL, 1, buffer, 7, 1000);

        // ????????? ?? ???????????? (overflow bit ? ST2)
        if (!(buffer[6] & 0x08)) {
            // ??????? ????: Little Endian (??????? ???????)
            data->Mag_X_RAW = (int16_t)(buffer[1] << 8 | buffer[0]);
            data->Mag_Y_RAW = (int16_t)(buffer[3] << 8 | buffer[2]);
            data->Mag_Z_RAW = (int16_t)(buffer[5] << 8 | buffer[4]);

            // ???????????? ? ?????????? (????), ???????? ??????????
            data->Mx = (float)data->Mag_X_RAW * data->mag_sens_adj[0] * MAG_RESOLUTION_UT;
            data->My = (float)data->Mag_Y_RAW * data->mag_sens_adj[1] * MAG_RESOLUTION_UT;
            data->Mz = (float)data->Mag_Z_RAW * data->mag_sens_adj[2] * MAG_RESOLUTION_UT;
        }
    }
}

typedef struct {
    uint32_t rising;
    uint32_t falling;
    uint32_t pulse_width_us;
    uint8_t ready;
    uint8_t isRising;
} PWM_InputCapture_t;


PWM_InputCapture_t chaninput[3];
int pulterror = 0;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1){
     
    if( htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        if (chaninput[0].isRising)
        {
            chaninput[0].rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
            chaninput[0].isRising = 0;
        }
        else
        {
            chaninput[0].falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
            chaninput[0].isRising = 1;

            if (chaninput[0].falling >= chaninput[0].rising)
                chaninput[0].pulse_width_us = chaninput[0].falling - chaninput[0].rising;
            else
                chaninput[0].pulse_width_us = (0xFFFF - chaninput[0].rising + chaninput[0].falling + 1);

            chaninput[0].ready = 1;
        }
    }
        if( htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    {
        if (chaninput[1].isRising)
        {
            chaninput[1].rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_FALLING);
            chaninput[1].isRising = 0;
        }
        else
        {
            chaninput[1].falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_RISING);
            chaninput[1].isRising = 1;

            if (chaninput[1].falling >= chaninput[1].rising)
                chaninput[1].pulse_width_us = chaninput[1].falling - chaninput[1].rising;
            else
                chaninput[1].pulse_width_us = (0xFFFF - chaninput[1].rising + chaninput[1].falling + 1);

            chaninput[1].ready = 1;
        }
    }
            if( htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
    {
      pulterror = 0;
        if (chaninput[2].isRising)
        {
            chaninput[2].rising = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_FALLING);
            chaninput[2].isRising = 0;
        }
        else
        {
            chaninput[2].falling = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_RISING);
            chaninput[2].isRising = 1;

            if (chaninput[2].falling >= chaninput[2].rising)
                chaninput[2].pulse_width_us = chaninput[2].falling - chaninput[2].rising;
            else
                chaninput[2].pulse_width_us = (0xFFFF - chaninput[2].rising + chaninput[2].falling + 1);

            chaninput[2].ready = 1;
        }
    }
  }
}

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
    float roll = 0, pitch = 0;
int pultx = 0, pulty = 0;
int pultspeed = 0;
int numr = 0, nump = 0, np = 0,nr = 0;
    MPU9250_t MPU9250;
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  PidData px;
  PidData py;
chaninput[0].isRising = 1;
chaninput[1].isRising = 1;
chaninput[2].isRising = 1;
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
  MX_I2C1_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
      PID_init(&px,3,0.1,0.2,-38,38,-30,30,0.96);
      PID_init(&py,3,0.1,0.3,-38,38,-30,30,0.96);

HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_1);
HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_2);
HAL_TIM_IC_Start_IT(&htim1, TIM_CHANNEL_3);

HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

  if (MPU9250_Init(&hi2c1,&MPU9250)) {

  } else {

    while(1);
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t lasttime = 0;
  int c = 0;
  const float alpha = 0.88;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (chaninput[0].ready)
    {
      
    chaninput[0].ready = 0;
pultx = ((int)chaninput[0].pulse_width_us - 1500) / 14.0f;

    }
    if (chaninput[1].ready)
    {
      
    chaninput[1].ready = 0;
pulty = ((int)chaninput[1].pulse_width_us - 1550) / 13.0f;

    }
        if (chaninput[2].ready)
    {
      
    chaninput[2].ready = 0;
pultspeed = chaninput[2].pulse_width_us;
if(pultspeed > 2000) pultspeed = 2000;
if(pultspeed < 1200) pultspeed = 1000;

    }

    if(c > 5)
    {
          uint32_t now = HAL_GetTick();
    float dt = (float)(now - lasttime) / 1000.0f;
    lasttime = now;
      
    MPU9250_Read_Accel(&hi2c1, &MPU9250);
    MPU9250_Read_Gyro(&hi2c1, &MPU9250);
    MPU9250_Read_Mag(&hi2c1, &MPU9250);

      float accRoll = atan2(MPU9250.Ay, MPU9250.Az) * 180.0 / PI;
      float accPitch = atan2(-MPU9250.Ax, sqrt(MPU9250.Ay * MPU9250.Ay + MPU9250.Az * MPU9250.Az)) * 180.0 / PI;
   
      roll = alpha * (roll + (MPU9250.Gx * dt)) + (1.0 - alpha) * accRoll;
      pitch = alpha * (pitch + (MPU9250.Gy * dt)) + (1.0 - alpha) * accPitch;


     float pidx = calculate(&px, roll, pultx, dt);
     float pidy = calculate(&py, pitch-7, pulty, dt);

     
      c = 0;
      
      float servo1 = (pidx + pidy);
      if(servo1 > 37.5f) servo1 = 37.5f;
      if(servo1 < -37.5f) servo1 = -37.5f;
      
      float servo2 = (pidx + -pidy);
      if(servo2 > 37.5f) servo2 = 37.5f;
      if(servo2 < -37.5f) servo2 = -37.5f;
      

      
      int duty1 = 1500 + (servo1 * 13.33f) + 1; 
      int duty2 = 1500 + (servo2 * 13.33f) + 1; 
      
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, duty1);
      __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty2);
      if(pulterror < 1000) __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pultspeed);
      else __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 1000);
      pulterror++;
    }
    HAL_Delay(8); 
    c++;
    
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{
  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71; // 1 us per tick (for 72MHz timer clock)
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999; // Max period for 16-bit timer
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE; // Захват по обоим фронтам
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;         // Прямой вход
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;

  if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_1) != HAL_OK) 
  {
    Error_Handler();
  }
   if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
   {
     Error_Handler();
   }
   if (HAL_TIM_IC_ConfigChannel(&htim1, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
   {
     Error_Handler();
   }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
