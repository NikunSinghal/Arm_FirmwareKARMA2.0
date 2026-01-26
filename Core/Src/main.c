/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "AxelFlow.h"
#include "AxelFlow_Debug.h"
#include "AxelFlow_Serial.h"
#include "string.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

#define MAX_SERVOS 10


/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */


//NOTE: CHECK PARSE USB COMMAND FOR THE COMMANDS TO TYPE IN SERIAL
//commands entered in serial monitor
typedef enum {
    CMD_UNKNOWN = 0,
    CMD_PING,
    CMD_SET_POS,
    CMD_SET_SPEED,
    CMD_SET_SPEED_RPM,
    CMD_GET_POS,
    CMD_GET_POS_ANGLE,
    CMD_GET_MAX_TORQUE,
    CMD_GET_BAUD,
    CMD_GET_SPEED,
	CMD_GET_PRESENT_LOAD,
	CMD_GET_TORQUE_ENABLE_STATUS,
	CMD_SET_TORQUE_ENABLE_STATUS,
    CMD_GET_SPEED_RPM,
	CMD_GET_ID,
	CMD_GET_ID_AND_BAUD,
	CMD_CHANGE_BAUD,
	CMD_REBOOT,
	CMD_RESET,
	   CMD_GRIP,
	   CMD_RELEASE,
	   CMD_GET_SHUTDOWN_STATUS,
	       CMD_SET_SHUTDOWN_STATUS
	   // 👈 add after CMD_GRIP

} usb_cmd_t;



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
Status_Packet status;

char message[1024];
char mess[100];
extern uint8_t usb_rx_buffer[128];
extern uint32_t usb_rx_length;
extern uint8_t usb_rx_flag;

int idunknown;


Servo servos[MAX_SERVOS];// for multiple servos on same line








/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



static inline void usb_ok(void) {
    CDC_Transmit_FS((uint8_t*)"OK\r\n", 4);
}

static inline void usb_err(const char *err) {
    CDC_Transmit_FS((uint8_t*)err, strlen(err));
}

static inline int parse_id(char **p) {
    int id = atoi(*p);
    if (id < 0 || id >= MAX_SERVOS)
        return -1;
    while (**p && **p != ' ') (*p)++;
    if (**p) (*p)++;
    return id;
}







//parses entered command to cases
usb_cmd_t parse_usb_command(uint8_t *data, uint32_t len)
{
    char cmd[32];
    uint32_t i = 0;

    if (len == 0 || len >= sizeof(cmd))
        return CMD_UNKNOWN;

    /* Copy only command token (stop at space / CR / LF) EG: for something entered like SET_POS 80, it parses till blank */
    while (i < len && data[i] != ' ' && data[i] != '\r' && data[i] != '\n')
    {
        cmd[i] = data[i];
        i++;
    }
    cmd[i] = '\0';

    if (!strcmp(cmd, "PING")) return CMD_PING;
    if (!strcmp(cmd, "SET_POS")) return CMD_SET_POS;
    if (!strcmp(cmd, "SET_SPEED")) return CMD_SET_SPEED;
    if (!strcmp(cmd, "SET_SPEED_RPM")) return CMD_SET_SPEED_RPM;
    if (!strcmp(cmd, "GET_POS")) return CMD_GET_POS;
    if (!strcmp(cmd, "GET_POS_ANGLE")) return CMD_GET_POS_ANGLE;
    if (!strcmp(cmd, "GET_MAX_TORQUE")) return CMD_GET_MAX_TORQUE;
    if (!strcmp(cmd, "GET_PRESENT_LOAD")) return CMD_GET_PRESENT_LOAD;
    if (!strcmp(cmd, "GET_BAUD")) return CMD_GET_BAUD;
    if (!strcmp(cmd, "GET_SPEED")) return CMD_GET_SPEED;
    if (!strcmp(cmd, "GET_TORQUE_ENABLE_STATUS")) return CMD_GET_TORQUE_ENABLE_STATUS;
    if (!strcmp(cmd, "SET_TORQUE_ENABLE_STATUS")) return CMD_SET_TORQUE_ENABLE_STATUS;
    if (!strcmp(cmd, "GET_SPEED_RPM")) return CMD_GET_SPEED_RPM;
    if (!strcmp(cmd, "GET_ID")) return CMD_GET_ID;
    if (!strcmp(cmd, "GET_ID_AND_BAUD")) return CMD_GET_ID_AND_BAUD;
    if (!strcmp(cmd, "CHANGE_BAUD")) return CMD_CHANGE_BAUD;
    if (!strcmp(cmd, "REBOOT")) return CMD_REBOOT;
    if (!strcmp(cmd, "RESET")) return CMD_RESET;
    if (!strcmp(cmd, "GRIP")) return CMD_GRIP;
    if (!strcmp(cmd, "RELEASE")) return CMD_RELEASE;
    if (!strcmp(cmd, "GET_SHUTDOWN")) return CMD_GET_SHUTDOWN_STATUS;
    if (!strcmp(cmd, "SET_SHUTDOWN")) return CMD_SET_SHUTDOWN_STATUS;



    return CMD_UNKNOWN;
}







typedef struct
{
    uint8_t  id;
    uint32_t baud;
    uint8_t  found;
} ServoScanResult;


ServoScanResult scanIDAndBaud(Servo servo)
{
    ServoScanResult result = {
        .id = 0xFF,
        .baud = 0,
        .found = 0
    };

    uint8_t original_id = servo.id;

    uint32_t baudRates[] = {
        9600, 19200, 57600, 115200,
        200000, 250000, 400000, 500000, 1000000
    };

    UART_HandleTypeDef *huart = &servo.huartx;   // ✅ FIX HERE

    for (uint8_t b = 0; b < sizeof(baudRates)/sizeof(baudRates[0]); b++)
    {
        /* reconfigure SAME UART handle in-place */
        HAL_UART_DeInit(huart);
        huart->Init.BaudRate = baudRates[b];
        HAL_HalfDuplex_Init(huart);
        HAL_Delay(3);

        for (uint8_t id = ID_MIN; id <= ID_MAX; id++)
        {
            servo.id = id;

            if (ping(servo))
            {
                servo.id = original_id;

                result.id = id;
                result.baud = baudRates[b];
                result.found = 1;
                return result;
            }

            HAL_Delay(2);
        }
    }

    servo.id = original_id;
    return result;
}

void gripObject(
    Servo servo,
    float startAngle,     // open angle (deg)
    float maxAngle,       // max close angle (deg)
    float stepAngle,      // small increment (deg)
    float speed,          // slow speed (%)
    float maxLoad         // stop load threshold
)
{
    // Enable torque
    setTorqueEnableStatus(1, servo);
    HAL_Delay(5);

    // Set slow speed
    setSpeed(speed, servo);
    HAL_Delay(5);

    // Move to open position
    setPosition(startAngle, servo);
    HAL_Delay(300);

    float angle = startAngle;

    while (angle <= maxAngle)
    {
        angle += stepAngle;
        setPosition(angle, servo);

        HAL_Delay(20);   // allow load to update

        float load = getPresentLoad(servo);
        char msg[32];
        snprintf(msg, sizeof(msg), "LOAD: %.3f\r\n", load);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));

        // Stop gripping when load limit reached
        if (load >= maxLoad)
        {
            // Hold position at contact point
            setPosition(angle, servo);
            break;
        }
    }

    // Optional: eliminate jitter while holding
    setSpeed(0, servo);
}
void releaseObject(
    Servo servo,
    float openAngle,   // fully open angle
    float speed        // release speed (%)
)
{
    // Enable torque (needed to move)
    setTorqueEnableStatus(1, servo);
    HAL_Delay(10);

    // Set release speed
    setSpeed(speed, servo);
    HAL_Delay(10);

    // Move to open position
    setPosition(openAngle, servo);
    HAL_Delay(300);

    // Optional: disable torque after release
    setTorqueEnableStatus(0, servo);
}




Status_Packet setSpeedinRPM(float rpm, Servo servo);

void USB_Command_Handle(uint8_t *data, uint32_t len, Servo *servos)
{
    usb_cmd_t cmd = parse_usb_command(data, len);
    char *p = (char *)data;

    switch (cmd)
    {
    case CMD_PING:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }

        if (!*p) {
            usb_err("ERR ARG\r\n");
            break;
        }
        p++;

        int id = parse_id(&p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        if (ping(servos[id])) {
            usb_ok();
        } else {
            usb_err("PING ERR\r\n");
        }

        break;
    }




    case CMD_SET_POS:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;
        int id = parse_id(&p);
        if (id < 0) { usb_err("ERR ID\r\n"); break; }

        int angle = atoi(p);
        if (angle < 0 || angle > 300) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        setPosition(angle, servos[id]);
        usb_ok();
        break;
    }

    case CMD_SET_SPEED:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = parse_id(&p);
        if (id < 0) { usb_err("ERR ID\r\n"); break; }

        float speed = atof(p);
        if (speed < 0.0f || speed > 100.0f) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        setSpeed(speed, servos[id]);
        usb_ok();
        break;
    }

    case CMD_SET_SPEED_RPM:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = parse_id(&p);
        if (id < 0) { usb_err("ERR ID\r\n"); break; }

        float rpm = atof(p);
        if (rpm < 0.0f) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        setSpeedinRPM(rpm, servos[id]);
        usb_ok();
        break;
    }

    case CMD_GET_POS:
    case CMD_GET_POS_ANGLE:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = atoi(p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        float angle = getPositionAngle(servos[id]);
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", angle);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        break;
    }

    case CMD_GET_SPEED:
    case CMD_GET_SPEED_RPM:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = atoi(p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        float rpm = getSpeedRPM(servos[id]);
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", rpm);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        break;
    }

    case CMD_GET_MAX_TORQUE:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = atoi(p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        float tq = getMaxTorque(servos[id]);
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", tq);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        break;
    }

    case CMD_GET_BAUD:
    {
        uint32_t baud = scanBaudRate(servos[0]);
        char msg[32];
        snprintf(msg, sizeof(msg), "%lu\r\n", baud);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        break;
    }

    case CMD_GET_PRESENT_LOAD:
    {
    	while (*p && *p != ' ') { p++; }
		if (!*p) { usb_err("ERR ARG\r\n"); break; }
		p++;

		int id = atoi(p);
		if (id < 0 || id >= MAX_SERVOS) {
			usb_err("ERR ID\r\n");
			break;
		}

		float present_tq = getPresentLoad(servos[id]);
		char msg[32];
		snprintf(msg, sizeof(msg), "%.3f\r\n", present_tq);
		CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
		break;

    }



    case CMD_GET_TORQUE_ENABLE_STATUS:
    {
    	while (*p && *p != ' ') { p++; }
		if (!*p) { usb_err("ERR ARG\r\n"); break; }
		p++;

		int id = atoi(p);
		if (id < 0 || id >= MAX_SERVOS) {
			usb_err("ERR ID\r\n");
			break;
		}

		float present_tq = getTorqueEnableStatus(servos[id]);
		char msg[32];
		snprintf(msg, sizeof(msg), "%.3f\r\n", present_tq);
		CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
		break;

    }


    case CMD_SET_TORQUE_ENABLE_STATUS:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = parse_id(&p);
        if (id < 0) { usb_err("ERR ID\r\n"); break; }

        /* skip space before value */
        while (*p == ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }

        int value = atoi(p);
        if (value != 0 && value != 1) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        setTorqueEnableStatus(value, servos[id]);
        usb_ok();
        break;
    }


    case CMD_GET_ID:
    {
        uint8_t id = scanID(servos[0]);   // scan using any initialized servo object

        if (id == 0xFF)
        {
            usb_err("NO SERVO\r\n");
        }
        else
        {
            char msg[16];
            snprintf(msg, sizeof(msg), "%u\r\n", id);
            CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        }
        break;
    }
    case CMD_GET_ID_AND_BAUD:
    {
        ServoScanResult res = scanIDAndBaud(servos[0]);

        if (!res.found)
        {
            usb_err("NO SERVO\r\n");
        }
        else
        {
            char msg[48];
            snprintf(msg, sizeof(msg),
                     "ID=%u BAUD=%lu\r\n",
                     res.id, res.baud);

            CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        }
        break;
    }

    case CMD_CHANGE_BAUD:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        /* parse servo index */
        int idx = parse_id(&p);
        if (idx < 0) { usb_err("ERR ID\r\n"); break; }

        /* parse baud */
        uint32_t baud = atoi(p);
        if (baud == 0) {
            usb_err("ERR BAUD\r\n");
            break;
        }

        Status_Packet st = changeBaudRate(baud, servos[idx]);
        print_status(st, 0);

        usb_ok();
        break;
    }
    case CMD_REBOOT:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) {
            usb_err("ERR ARG\r\n");
            break;
        }
        p++;

        int id = parse_id(&p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }
        reboot(servos[id]);
        usb_ok();
        break;
    }
    case CMD_RESET:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) {
            usb_err("ERR ARG\r\n");
            break;
        }
        p++;

        int id = parse_id(&p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        resetServo(servos[id]);
        usb_ok();
        break;
    }

    case CMD_GRIP:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = parse_id(&p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        float startAngle = atof(p);
        while (*p && *p != ' ') p++; if (*p) p++;

        float maxAngle = atof(p);
        while (*p && *p != ' ') p++; if (*p) p++;

        float stepAngle = atof(p);
        while (*p && *p != ' ') p++; if (*p) p++;

        float speed = atof(p);
        while (*p && *p != ' ') p++; if (*p) p++;

        float maxLoad = atof(p);

        gripObject(
            servos[id],
            startAngle,
            maxAngle,
            stepAngle,
            speed,
            maxLoad
        );

        usb_ok();
        break;
    }

    case CMD_GET_SHUTDOWN_STATUS:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = atoi(p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        int status = getShutdownStatus(servos[id]);
        if (status < 0) {
            usb_err("ERR READ\r\n");
            break;
        }

        char msg[32];
        snprintf(msg, sizeof(msg), "0x%02X\r\n", status);
        CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
        break;
    }
    case CMD_SET_SHUTDOWN_STATUS:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;

        int id = parse_id(&p);
        if (id < 0 || id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        uint8_t mask = (uint8_t)strtol(p, NULL, 0);  // supports hex (0x..) or decimal

        Status_Packet st = setShutdownStatus(mask, servos[id]);
        if (st.Error != 0) {
            usb_err("ERR WRITE\r\n");
            break;
        }

        usb_ok();
        break;
    }

    default:
        usb_err("ERR CMD\r\n");
        break;
    }
}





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
  MX_USART1_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  UART_HandleTypeDef servo1_UART_Handle = AxelFlow_UART_Init(USART1, 1000000);
  servos[0] = AxelFlow_servo_init(0x00, &servo1_UART_Handle, false);
  servos[1]= AxelFlow_servo_init(0x01 ,&servo1_UART_Handle, false);
  servos[2]= AxelFlow_servo_init(0x02 ,&servo1_UART_Handle, false);
  servos[3]= AxelFlow_servo_init(0x03 ,&servo1_UART_Handle, false);
  servos[4]= AxelFlow_servo_init(0x04 ,&servo1_UART_Handle, false);
  servos[5]= AxelFlow_servo_init(0x05 ,&servo1_UART_Handle, false);
  servos[6]= AxelFlow_servo_init(0x06 ,&servo1_UART_Handle, false);
  servos[7]= AxelFlow_servo_init(0x07 ,&servo1_UART_Handle, false);
  servos[8]= AxelFlow_servo_init(0x08 ,&servo1_UART_Handle, false);
  servos[9]= AxelFlow_servo_init(0x09 ,&servo1_UART_Handle, false);
for(int i = 0; i<10; i++)
{
	Status_Packet set_status = setCCWLimit(300, servos[i]);
	  print_status(set_status, 0);

	  set_status = setCWLimit(0, servos[i]);
	  print_status(set_status, 0);
	  HAL_Delay(10);
	    setMaxTorque(100,servos[i]);
	    HAL_Delay(10);
	    setRunningTorque(100, servos[i]);
	    HAL_Delay(10);
	    setTorqueEnableStatus(1,servos[i]);
	    HAL_Delay(10);

        print_status(set_status, 0);

}



  float torque =getMaxTorque(servos[0]);
  float fm = getTorqueEnableStatus(servos[0]);
  //idunknown=scanID(servos[0]);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  char msg[32];
	        snprintf(msg, sizeof(msg), "%f\r\n", fm);
	        //CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
//	  status = setPosition(10, servo1);
//	     print_status(status, 0);
//	     HAL_Delay(1000);
//
//		  sprintf(message,"%f\n",getPositionAngle(servo1));
//		  CDC_Transmit_FS((uint8_t*)message, strlen(message));
//
//	     status = setPosition(50, servo1);
//	     print_status(status, 0);
//	     HAL_Delay(1000);
//
//
//		  sprintf(message,"%f\n",getPositionAngle(servo1));
//		  CDC_Transmit_FS((uint8_t*)message, strlen(message));


	  if (usb_rx_flag)           // only enter when new data arrives
	  {
		  usb_rx_flag = 0;       // clear immediately
		  USB_Command_Handle(usb_rx_buffer, usb_rx_length, servos);
//		  char msg[32];
//		  snprintf(msg, sizeof(msg), "%i\r\n", scanID(servos[0]));
//		  CDC_Transmit_FS((uint8_t *)msg, strlen(msg));

		  usb_rx_length = 0;
	  }

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 1000000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_HalfDuplex_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
