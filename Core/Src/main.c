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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_bridge.h"
#include "AxelFlow.h"
#include "AxelFlow_Debug.h"
#include "AxelFlow_Serial.h"
#include "string.h"
#include <math.h>
#if !USE_CAN_TRANSPORT
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#endif
/* USER CODE END Includes */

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
	CMD_CHANGE_ID,
	CMD_REBOOT,
	CMD_RESET,
	CMD_FULL_RESET,
	CMD_SET_POS_LOAD,
	   CMD_GRIP,
	   CMD_SET_GRIP,
	   CMD_RELEASE,
	   CMD_GET_SHUTDOWN_STATUS,
	       CMD_SET_SHUTDOWN_STATUS,
	   CMD_GRIPPER
	   // 👈 add after CMD_GRIP

} usb_cmd_t;



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAX_SERVOS 10

/* ========================================================================== */
/*                           GRIPPER CONFIGURATION                            */
/*  Edit these defined parameters as per your mechanical arm requirements:    */
/* ========================================================================== */
#define GRIPPER_SERVO_ID            0       /* Default gripper servo index in servos[] (0 to MAX_SERVOS-1) */
#define GRIPPER_MAX_OPEN_ANGLE      60.0f    /* Max opened angle in degrees (edit as per requirement)       */
#define GRIPPER_MAX_CLOSE_ANGLE     110.0f  /* Max closed angle in degrees (edit as per requirement)       */
#define GRIPPER_LOAD_THRESHOLD      10.0f   /* Load threshold percentage (keep it 20 for now)            */
#define GRIPPER_STEP_ANGLE          1.0f    /* Step increment angle while closing (degrees)              */
#define GRIPPER_STEP_DELAY_MS       1      /* Delay between steps in ms                                 */
#define GRIPPER_SPEED               90.0f   /* Gripper movement speed (%)                                */
/* ========================================================================== */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
#if USE_CAN_TRANSPORT
CAN_HandleTypeDef hcan;
#endif

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
Status_Packet status;

char message[1024];
char mess[100];

int idunknown;


Servo servos[MAX_SERVOS];// for multiple servos on same line

static volatile uint8_t load_monitor_active = 0U;
static Servo load_monitor_servo;
static uint32_t load_monitor_last_tick = 0U;








/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM3_Init(void);
#if USE_CAN_TRANSPORT
static void MX_CAN_Init(void);
#endif
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



static inline void usb_send(const char *msg) {
#if USE_CAN_TRANSPORT
    CAN_Bridge_Send(msg);
#else
    uint8_t retry = 0;
    uint16_t len = (uint16_t)strlen(msg);
    while (CDC_Transmit_FS((uint8_t *)msg, len) == USBD_BUSY && retry++ < 10) {
        HAL_Delay(1);
    }
#endif
}

static inline void usb_ok(void) {
    usb_send("OK\r\n");
}

static inline void usb_err(const char *err) {
    usb_send(err);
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

    if (len == 0)
        return CMD_UNKNOWN;

    /* Copy only command token (stop at space / CR / LF) EG: for something entered like SET_POS 80, it parses till blank */
    while (i < len && data[i] != ' ' && data[i] != '\r' && data[i] != '\n')
    {
        if (i >= sizeof(cmd) - 1)
            return CMD_UNKNOWN;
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
    if (!strcmp(cmd, "CHANGE_ID")) return CMD_CHANGE_ID;
    if (!strcmp(cmd, "SET_ID")) return CMD_CHANGE_ID;
    if (!strcmp(cmd, "CHANGE_SERVO_ID")) return CMD_CHANGE_ID;
    if (!strcmp(cmd, "SET_SERVO_ID")) return CMD_CHANGE_ID;
    if (!strcmp(cmd, "REBOOT")) return CMD_REBOOT;
    if (!strcmp(cmd, "RESET")) return CMD_RESET;
    if (!strcmp(cmd, "FULL_RESET")) return CMD_FULL_RESET;
    if (!strcmp(cmd, "FACTORY_RESET")) return CMD_FULL_RESET;
    if (!strcmp(cmd, "RESET_SERVO")) return CMD_FULL_RESET;
    if (!strcmp(cmd, "RESET_ID")) return CMD_FULL_RESET;
    if (!strcmp(cmd, "HARD_RESET")) return CMD_FULL_RESET;
    if (!strcmp(cmd, "GRIP")) return CMD_GRIP;
    if (!strcmp(cmd, "SET_GRIP")) return CMD_SET_GRIP;
    if (!strcmp(cmd, "RELEASE")) return CMD_RELEASE;
    if (!strcmp(cmd, "GET_SHUTDOWN")) return CMD_GET_SHUTDOWN_STATUS;
    if (!strcmp(cmd, "SET_SHUTDOWN")) return CMD_SET_SHUTDOWN_STATUS;
    if (!strcmp(cmd, "SET_POS_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "POS_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "LOAD_MODE")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "MODE_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "MONITOR_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SET_POS_MONITOR")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SET_POS_AND_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SET_POS_GET_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "CONTINUOUS_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SET_POS_CONT_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SHOW_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "SET_LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "LOAD")) return CMD_SET_POS_LOAD;
    if (!strcmp(cmd, "GRIPPER")) return CMD_GRIPPER;
    if (!strcmp(cmd, "SET_GRIPPER")) return CMD_GRIPPER;



    return CMD_UNKNOWN;
}







typedef struct
{
    uint8_t  id;
    uint32_t baud;
    uint8_t  found;
} ServoScanResult;


static const uint32_t k_dynamixel_bauds[] = {
    1000000, 57600, 115200, 500000,
    400000, 250000, 200000, 19200, 9600
};

static void sync_servos_uart_baud(Servo *servo_list, uint32_t baud)
{
    UART_HandleTypeDef updated = AxelFlow_UART_Init(USART1, baud);
    huart1 = updated;
    for (int i = 0; i < MAX_SERVOS; i++) {
        servo_list[i].huartx = updated;
    }
    HAL_Delay(3);
}

ServoScanResult scanIDAndBaud(Servo servo)
{
    ServoScanResult result = {
        .id = 0xFF,
        .baud = 0,
        .found = 0
    };

    uint8_t original_id = servo.id;
    uint32_t original_baud = (servo.huartx.Init.BaudRate != 0U) ? servo.huartx.Init.BaudRate : 1000000U;
    USART_TypeDef *uart_inst = (servo.huartx.Instance != NULL) ? servo.huartx.Instance : USART1;

    /* Fast pass: check common servo indices (0..MAX_SERVOS-1) across all standard bauds */
    for (uint8_t b = 0; b < sizeof(k_dynamixel_bauds) / sizeof(k_dynamixel_bauds[0]); b++)
    {
        servo.huartx = AxelFlow_UART_Init(uart_inst, k_dynamixel_bauds[b]);
        HAL_Delay(3);

        for (uint8_t id = 0; id < MAX_SERVOS; id++)
        {
            servo.id = id;
            if (ping(servo))
            {
                servo.id = original_id;
                result.id = id;
                result.baud = k_dynamixel_bauds[b];
                result.found = 1;
                return result;
            }
        }
    }

    /* Extended pass: check IDs 10..ID_MAX at the three most common Dynamixel bauds */
    const uint32_t ext_bauds[] = { 1000000, 57600, 115200 };
    for (uint8_t b = 0; b < sizeof(ext_bauds) / sizeof(ext_bauds[0]); b++)
    {
        servo.huartx = AxelFlow_UART_Init(uart_inst, ext_bauds[b]);
        HAL_Delay(3);

        for (uint8_t id = MAX_SERVOS; id <= ID_MAX; id++)
        {
            servo.id = id;
            if (ping(servo))
            {
                servo.id = original_id;
                result.id = id;
                result.baud = ext_bauds[b];
                result.found = 1;
                return result;
            }
        }
    }

    (void)AxelFlow_UART_Init(uart_inst, original_baud);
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
        usb_send(msg);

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




void controlGripper(Servo servo, uint8_t state)
{
    // Enable torque so servo can move and maintain position
    setTorqueEnableStatus(1, servo);
    HAL_Delay(5);

    if (state == 0)
    {
        // ------------------------------------------------------------------
        // OPEN COMMAND (0): Move to max opened angle and maintain position
        // ------------------------------------------------------------------
        setSpeed(GRIPPER_SPEED, servo);
        HAL_Delay(5);

        setPosition(GRIPPER_MAX_OPEN_ANGLE, servo);
        HAL_Delay(300);

        // Maintain open position with torque enabled
        setPosition(GRIPPER_MAX_OPEN_ANGLE, servo);
    }
    else
    {
        // ------------------------------------------------------------------
        // CLOSE COMMAND (1): Close until load reaches threshold, then stop and hold
        // ------------------------------------------------------------------
        setSpeed(GRIPPER_SPEED, servo);
        HAL_Delay(5);

        float openAngle  = GRIPPER_MAX_OPEN_ANGLE;
        float closeAngle = GRIPPER_MAX_CLOSE_ANGLE;
        float stepSize   = fabsf(GRIPPER_STEP_ANGLE);
        if (stepSize < 0.1f) {
            stepSize = 1.0f;
        }

        // Determine closing direction (1: increasing angle, -1: decreasing angle)
        int dir = (closeAngle >= openAngle) ? 1 : -1;

        // Determine starting angle: use current position if within range, else openAngle
        float currentAngle = getPositionAngle(servo);
        if (currentAngle < 0.0f || currentAngle > 300.0f)
        {
            currentAngle = openAngle;
        }
        else
        {
            if (dir == 1)
            {
                if (currentAngle < openAngle || currentAngle > closeAngle)
                    currentAngle = openAngle;
            }
            else
            {
                if (currentAngle > openAngle || currentAngle < closeAngle)
                    currentAngle = openAngle;
            }
        }
        int count=0;
        int val=0;
        int old;
        while (1)
        {
            // Advance towards close angle
            if (dir == 1)
            {
                currentAngle += stepSize;
                if (currentAngle > closeAngle) currentAngle = closeAngle;
            }
            else
            {
                currentAngle -= stepSize;
                if (currentAngle < closeAngle) currentAngle = closeAngle;
            }

            setPosition(currentAngle, servo);
            HAL_Delay(GRIPPER_STEP_DELAY_MS);

            // Read present load and check threshold
            float load = getPresentLoad(servo);
            float absLoad = fabsf(load);
            // Stop and maintain position if load crossed threshold (keep it 20 for now)
            if (absLoad >= GRIPPER_LOAD_THRESHOLD)
            {
            	old=absLoad;
            	if (old==absLoad){
            		count++;
            	}
            	if (count>2){
                setPosition(currentAngle, servo);
                break;
            	}
            }

            // Check if max closed angle has been reached
            if ((dir == 1 && currentAngle >= closeAngle) ||
                (dir == -1 && currentAngle <= closeAngle))
            {
                setPosition(currentAngle, servo);
                break;
            }
        }

        // Maintain position at contact point
        setPosition(currentAngle, servo);
        setSpeed(0, servo);
    }
}

void showPresentLoadAtPosition(
    Servo servo,
    float angle
)
{
    // Enable torque
    setTorqueEnableStatus(1, servo);
    HAL_Delay(5);

    // Move to target position
    setPosition(angle, servo);
    HAL_Delay(20);

    // Start non-blocking 50 ms load reporting in main loop until next command arrives
    load_monitor_servo = servo;
    load_monitor_last_tick = HAL_GetTick() - 50U;
    load_monitor_active = 1U;
}

Status_Packet setSpeedinRPM(float rpm, Servo servo);

static void set_servo_uart_baud(UART_HandleTypeDef *huart, uint32_t baud)
{
    huart->gState = HAL_UART_STATE_READY;
    huart->Init.BaudRate = baud;
    HAL_HalfDuplex_Init(huart);
    HAL_Delay(3);
}

static bool parse_int_token(char **p, int *out)
{
    while (**p == ' ') (*p)++;
    if (!**p || **p == '\r' || **p == '\n')
        return false;

    char *end = NULL;
    long val = strtol(*p, &end, 10);
    if (end == *p)
        return false;
    if (*end != '\0' && *end != ' ' && *end != '\r' && *end != '\n')
        return false;

    *out = (int)val;
    *p = end;
    return true;
}

/**
 * @brief Factory-reset a servo at current_id (erasing all EEPROM/RAM settings)
 *        and assign it new_id once it comes back online.
 */
static void full_reset_servo_with_id(int current_id, int new_id, Servo *servos)
{
    if (current_id < ID_MIN || current_id > ID_MAX || current_id == BROADCAST_ID) {
        usb_err("ERR ID\r\n");
        return;
    }
    if (new_id < ID_MIN || new_id > ID_MAX || new_id == BROADCAST_ID) {
        usb_err("ERR RANGE\r\n");
        return;
    }

    Servo target_servo = servos[0];
    for (int i = 0; i < MAX_SERVOS; i++) {
        if (servos[i].id == (uint8_t)current_id) {
            target_servo = servos[i];
            break;
        }
    }
    target_servo.id = (uint8_t)current_id;

    const uint32_t baudRates[] = {
        1000000, 115200, 500000, 400000,
        250000, 200000, 57600, 19200, 9600
    };

    bool found = false;
    for (uint8_t attempt = 0; attempt < 3 && !found; attempt++) {
        found = ping(target_servo);
    }
    if (!found) {
        for (uint8_t b = 0; b < sizeof(baudRates) / sizeof(baudRates[0]); b++) {
            set_servo_uart_baud(&target_servo.huartx, baudRates[b]);
            if (ping(target_servo)) {
                found = true;
                break;
            }
        }
    }

    if (!found) {
        sync_servos_uart_baud(servos, 1000000);
        usb_err("NO SERVO\r\n");
        return;
    }

    /* Send Dynamixel factory reset (0x06): resets all EEPROM & RAM to defaults */
    resetServo(target_servo);

    /* Wait for EEPROM erase/reset and internal servo reboot */
    HAL_Delay(500);

    /* After factory reset, check AX-12A (1 Mbps), 115200 bps, and MX-series (57600 bps) */
    Servo reset_target = target_servo;
    bool reset_ready = false;
    const uint32_t reset_bauds[] = { 1000000, 115200, 57600 };
    const uint8_t reset_ids[] = { 0x01, (uint8_t)current_id };
    uint8_t id_count = (current_id == 1) ? 1 : 2;

    for (uint8_t b = 0; b < sizeof(reset_bauds) / sizeof(reset_bauds[0]) && !reset_ready; b++) {
        set_servo_uart_baud(&reset_target.huartx, reset_bauds[b]);
        int max_attempts = (b == 0) ? 10 : 4;
        for (int attempt = 0; attempt < max_attempts && !reset_ready; attempt++) {
            for (uint8_t k = 0; k < id_count; k++) {
                reset_target.id = reset_ids[k];
                if (ping(reset_target)) {
                    reset_ready = true;
                    break;
                }
            }
            if (!reset_ready) {
                HAL_Delay(50);
            }
        }
    }

    if (!reset_ready) {
        sync_servos_uart_baud(servos, 1000000);
        usb_err("ERR RESET\r\n");
        return;
    }

    sync_servos_uart_baud(servos, reset_target.huartx.Init.BaudRate);

    bool write_ok = false;
    Servo verify_servo = reset_target;
    verify_servo.id = (uint8_t)new_id;

    for (int attempt = 0; attempt < 3; attempt++) {
        changeServoID((uint8_t)new_id, reset_target);
        HAL_Delay(50);
        if (ping(verify_servo)) {
            write_ok = true;
            break;
        }
        HAL_Delay(50);
    }

    if (!write_ok) {
        usb_err("ERR WRITE\r\n");
        return;
    }

    if (new_id < MAX_SERVOS) {
        servos[new_id].id = (uint8_t)new_id;
    }

    usb_ok();
}

void USB_Command_Handle(uint8_t *data, uint32_t len, Servo *servos)
{
    usb_cmd_t cmd = parse_usb_command(data, len);
    char *p = (char *)data;

    switch (cmd)
    {
    case CMD_PING:
    {
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }

        int id = -1;
        bool has_arg = parse_int_token(&p, &id);

        if (!has_arg) {
            /* No ID specified (per README): find first responding servo across 0..MAX_SERVOS-1 */
            uint32_t orig_baud = (servos[0].huartx.Init.BaudRate != 0U) ? servos[0].huartx.Init.BaudRate : 1000000U;
            int found_id = -1;

            for (int idx = 0; idx < MAX_SERVOS && found_id < 0; idx++) {
                if (ping(servos[idx])) {
                    found_id = idx;
                }
            }
            if (found_id < 0) {
                for (uint8_t b = 0; b < sizeof(k_dynamixel_bauds) / sizeof(k_dynamixel_bauds[0]) && found_id < 0; b++) {
                    if (k_dynamixel_bauds[b] == orig_baud) {
                        continue;
                    }
                    sync_servos_uart_baud(servos, k_dynamixel_bauds[b]);
                    for (int idx = 0; idx < MAX_SERVOS && found_id < 0; idx++) {
                        if (ping(servos[idx])) {
                            found_id = idx;
                        }
                    }
                }
            }

            if (found_id >= 0) {
                char msg[24];
                snprintf(msg, sizeof(msg), "OK ID=%d\r\n", found_id);
                usb_send(msg);
            } else {
                sync_servos_uart_baud(servos, orig_baud);
                usb_err("PING ERR\r\n");
            }
            break;
        }

        if (id < ID_MIN || id > ID_MAX || id == BROADCAST_ID) {
            usb_err("ERR ID\r\n");
            break;
        }

        Servo target = (id < MAX_SERVOS) ? servos[id] : servos[0];
        target.id = (uint8_t)id;

        bool alive = false;
        for (uint8_t attempt = 0; attempt < 3 && !alive; attempt++) {
            alive = ping(target);
        }

        if (!alive) {
            uint32_t orig_baud = (target.huartx.Init.BaudRate != 0U) ? target.huartx.Init.BaudRate : 1000000U;
            for (uint8_t b = 0; b < sizeof(k_dynamixel_bauds) / sizeof(k_dynamixel_bauds[0]) && !alive; b++) {
                if (k_dynamixel_bauds[b] == orig_baud) {
                    continue;
                }
                sync_servos_uart_baud(servos, k_dynamixel_bauds[b]);
                target.huartx = servos[0].huartx;
                alive = ping(target);
            }
            if (!alive) {
                sync_servos_uart_baud(servos, orig_baud);
            }
        }

        if (alive) {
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
        Status_Packet st_spd = setSpeed(10, servos[id]);
        Status_Packet st_pos = setPosition(angle, servos[id]);
        if ((st_spd.Error & 0x80) != 0 || (st_pos.Error & 0x80) != 0) {
            usb_err("ERR WRITE\r\n");
            break;
        }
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

        Status_Packet st_spd = setSpeed(speed, servos[id]);
        if ((st_spd.Error & 0x80) != 0) {
            usb_err("ERR WRITE\r\n");
            break;
        }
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
        if (angle < 0.0f) {
            usb_err("ERR READ\r\n");
            break;
        }
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", angle);
        usb_send(msg);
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
        if (rpm < 0.0f) {
            usb_err("ERR READ\r\n");
            break;
        }
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", rpm);
        usb_send(msg);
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
        if (tq < 0.0f) {
            usb_err("ERR READ\r\n");
            break;
        }
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", tq);
        usb_send(msg);
        break;
    }

    case CMD_GET_BAUD:
    {
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }
        int id = -1;
        uint32_t baud = 0;

        if (parse_int_token(&p, &id)) {
            if (id < ID_MIN || id > ID_MAX || id == BROADCAST_ID) {
                usb_err("ERR ID\r\n");
                break;
            }
            Servo target = (id < MAX_SERVOS) ? servos[id] : servos[0];
            target.id = (uint8_t)id;
            baud = scanBaudRate(target);
        } else {
            for (int idx = 0; idx < MAX_SERVOS && baud == 0; idx++) {
                baud = scanBaudRate(servos[idx]);
            }
        }

        if (baud != 0) {
            sync_servos_uart_baud(servos, baud);
        }

        char msg[32];
        snprintf(msg, sizeof(msg), "%lu\r\n", baud);
        usb_send(msg);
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
        usb_send(msg);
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

        uint8_t enabled = getTorqueEnableStatus(servos[id]);
        if (enabled == 0xFF) {
            usb_err("ERR READ\r\n");
            break;
        }
        char msg[32];
        snprintf(msg, sizeof(msg), "%.3f\r\n", (float)enabled);
        usb_send(msg);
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
            usb_send(msg);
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
            sync_servos_uart_baud(servos, res.baud);
            char msg[48];
            snprintf(msg, sizeof(msg),
                     "ID=%u BAUD=%lu\r\n",
                     res.id, res.baud);

            usb_send(msg);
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
        if ((st.Error & 0x80) == 0 && st.Header_1 == HEADER && st.Header_2 == HEADER) {
            sync_servos_uart_baud(servos, baud);
        }

        usb_ok();
        break;
    }
    case CMD_CHANGE_ID:
    {
        /* skip command */
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;
        while (*p == ' ') { p++; }
        if (!*p || *p == '\r' || *p == '\n') { usb_err("ERR ARG\r\n"); break; }

        int arg1 = atoi(p);
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }
        while (*p == ' ') { p++; }

        int current_id = -1;
        int new_id = -1;

        if (!*p || *p == '\r' || *p == '\n')
        {
            // Single argument provided: CHANGE_ID <new_id>
            new_id = arg1;
            if (ping(servos[0])) {
                current_id = servos[0].id;
            } else {
                current_id = scanID(servos[0]);
            }
            if (current_id == 0xFF || current_id < 0) {
                usb_err("NO SERVO\r\n");
                break;
            }
        }
        else
        {
            // Two arguments provided: CHANGE_ID <current_id> <new_id>
            current_id = arg1;
            new_id = atoi(p);
        }

        if (current_id < ID_MIN || current_id > ID_MAX || current_id == BROADCAST_ID) {
            usb_err("ERR ID\r\n");
            break;
        }

        if (new_id < ID_MIN || new_id > ID_MAX || new_id == BROADCAST_ID) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        Servo target_servo = servos[0];
        for (int i = 0; i < MAX_SERVOS; i++) {
            if (servos[i].id == (uint8_t)current_id) {
                target_servo = servos[i];
                break;
            }
        }
        target_servo.id = (uint8_t)current_id;

        Status_Packet st = changeServoID((uint8_t)new_id, target_servo);
        print_status(st, 0);

        for (int i = 0; i < MAX_SERVOS; i++) {
            if (servos[i].id == (uint8_t)current_id) {
                servos[i].id = (uint8_t)new_id;
            }
        }
        if (new_id < MAX_SERVOS) {
            servos[new_id].id = (uint8_t)new_id;
        }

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
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }

        int current_id = -1;
        if (!parse_int_token(&p, &current_id)) {
            usb_err("ERR ARG\r\n");
            break;
        }

        while (*p == ' ') { p++; }
        if (*p && *p != '\r' && *p != '\n') {
            int new_id = -1;
            if (!parse_int_token(&p, &new_id)) {
                usb_err("ERR ARG\r\n");
                break;
            }
            while (*p == ' ') { p++; }
            if (*p && *p != '\r' && *p != '\n') {
                usb_err("ERR ARG\r\n");
                break;
            }
            full_reset_servo_with_id(current_id, new_id, servos);
            break;
        }

        if (current_id < 0 || current_id >= MAX_SERVOS) {
            usb_err("ERR ID\r\n");
            break;
        }

        resetServo(servos[current_id]);
        usb_ok();
        break;
    }
    case CMD_FULL_RESET:
    {
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }

        int current_id = -1;
        int new_id = -1;
        if (!parse_int_token(&p, &current_id) || !parse_int_token(&p, &new_id)) {
            usb_err("ERR ARG\r\n");
            break;
        }
        while (*p == ' ') { p++; }
        if (*p && *p != '\r' && *p != '\n') {
            usb_err("ERR ARG\r\n");
            break;
        }

        full_reset_servo_with_id(current_id, new_id, servos);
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

        while (*p == ' ') { p++; }
        if (!*p || *p == '\r' || *p == '\n') {
            // Only 1 argument provided: GRIP <state (0 or 1)>
            int state = id;
            if (state != 0 && state != 1) {
                usb_err("ERR ARG\r\n");
                break;
            }
            controlGripper(servos[GRIPPER_SERVO_ID], (uint8_t)state);
            usb_ok();
            break;
        }

        char *p_check = p;
        float arg2 = atof(p_check);
        while (*p_check && *p_check != ' ' && *p_check != '\r' && *p_check != '\n') p_check++;
        while (*p_check == ' ') p_check++;

        if (!*p_check || *p_check == '\r' || *p_check == '\n')
        {
            // 2 arguments provided: GRIP <id> <state (0 or 1)>
            int state = (int)arg2;
            if (state != 0 && state != 1) {
                usb_err("ERR ARG\r\n");
                break;
            }
            controlGripper(servos[id], (uint8_t)state);
            usb_ok();
            break;
        }

        float startAngle = arg2;
        p = p_check;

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

        uint8_t shutdown = getShutdownStatus(servos[id]);
        if (shutdown == 0xFF) {
            usb_err("ERR READ\r\n");
            break;
        }

        char msg[32];
        snprintf(msg, sizeof(msg), "0x%02X\r\n", shutdown);
        usb_send(msg);
        break;
    }
    case CMD_SET_GRIP:
        {
            /* skip command */
            while (*p && *p != ' ') { p++; }
            if (!*p) { usb_err("ERR ARG\r\n"); break; }
            p++;
            int id = parse_id(&p);
            if (id < 0) { usb_err("ERR ID\r\n"); break; }

            int angle = atoi(p);
            if (angle < 0 || angle > 999) {
                usb_err("ERR RANGE\r\n");
                break;
            }
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, angle);

            usb_ok();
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

    case CMD_SET_POS_LOAD:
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

        while (*p == ' ') { p++; }
        if (!*p || *p == '\r' || *p == '\n') {
            usb_err("ERR ARG\r\n");
            break;
        }

        float angle = atof(p);
        if (angle < 0.0f || angle > 300.0f) {
            usb_err("ERR RANGE\r\n");
            break;
        }

        showPresentLoadAtPosition(servos[id], angle);
        break;
    }

    case CMD_GRIPPER:
    {
        while (*p && *p != ' ') { p++; }
        if (!*p) { usb_err("ERR ARG\r\n"); break; }
        p++;
        while (*p == ' ') { p++; }
        if (!*p || *p == '\r' || *p == '\n') { usb_err("ERR ARG\r\n"); break; }

        int arg1 = atoi(p);
        while (*p && *p != ' ' && *p != '\r' && *p != '\n') { p++; }
        while (*p == ' ') { p++; }

        int id = GRIPPER_SERVO_ID;
        int state = -1;

        if (!*p || *p == '\r' || *p == '\n')
        {
            // Single argument: GRIPPER <state (0 or 1)>
            state = arg1;
        }
        else
        {
            // Two arguments: GRIPPER <id> <state (0 or 1)>
            id = arg1;
            state = atoi(p);
        }

        if (id < 0 || id >= MAX_SERVOS)
        {
            usb_err("ERR ID\r\n");
            break;
        }

        if (state != 0 && state != 1)
        {
            usb_err("ERR ARG\r\n");
            break;
        }

        controlGripper(servos[id], (uint8_t)state);
        usb_ok();
        break;
    }

    case CMD_RELEASE:
    {
        while (*p && *p != ' ') { p++; }
        int id = GRIPPER_SERVO_ID;
        if (*p)
        {
            p++;
            while (*p == ' ') { p++; }
            if (*p && *p != '\r' && *p != '\n')
            {
                id = atoi(p);
            }
        }
        if (id < 0 || id >= MAX_SERVOS)
        {
            usb_err("ERR ID\r\n");
            break;
        }
        controlGripper(servos[id], 0);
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
#if USE_CAN_TRANSPORT
  MX_CAN_Init();
#else
  MX_USB_DEVICE_Init();
#endif
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
#if USE_CAN_TRANSPORT
  CAN_Bridge_Init(&hcan);
#endif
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
  for (int i = 0; i < MAX_SERVOS; i++)
  {
      if (!ping(servos[i]))
      {
          Status_Packet empty = {0};
          print_status(empty, 0);
          continue;
      }

      Status_Packet set_status = setCCWLimit(300, servos[i]);
      print_status(set_status, 0);

      set_status = setCWLimit(0, servos[i]);
      print_status(set_status, 0);
      HAL_Delay(10);
      setMaxTorque(100, servos[i]);
      HAL_Delay(10);
      setRunningTorque(100, servos[i]);
      HAL_Delay(10);
      setTorqueEnableStatus(1, servos[i]);
      HAL_Delay(10);

      print_status(set_status, 0);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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


#if USE_CAN_TRANSPORT
	  char cmd_buf[CAN_RX_BUFFER_SIZE];
	  while (CAN_Bridge_ReadLine(cmd_buf, sizeof(cmd_buf)))
	  {
		  uint32_t cmd_len = (uint32_t)strlen(cmd_buf);
		  load_monitor_active = 0U;
		  USB_Command_Handle((uint8_t *)cmd_buf, cmd_len, servos);
	  }
#else
	  if (usb_rx_flag)           // only enter when new data arrives
	  {
		  usb_rx_flag = 0;       // clear immediately
		  usb_rx_buffer[usb_rx_length] = '\0';
		  load_monitor_active = 0U;
		  USB_Command_Handle(usb_rx_buffer, usb_rx_length, servos);
//		  char msg[32];
//		  snprintf(msg, sizeof(msg), "%i\r\n", scanID(servos[0]));
//		  CDC_Transmit_FS((uint8_t *)msg, strlen(msg));

		  usb_rx_length = 0;
	  }
#endif

	  if (load_monitor_active)
	  {
		  uint32_t now = HAL_GetTick();
		  if ((now - load_monitor_last_tick) >= 50U)
		  {
			  load_monitor_last_tick = now;
			  float load = getPresentLoad(load_monitor_servo);
			  char load_msg[32];
			  snprintf(load_msg, sizeof(load_msg), "LOAD: %.3f\r\n", load);
			  usb_send(load_msg);
		  }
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
  htim3.Init.Prescaler = 959;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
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
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
#if USE_CAN_TRANSPORT
/**
  * @brief CAN Initialization Function
  *        APB1 (PCLK1) = 24 MHz -> 24 MHz / (3 * (1 + 13 + 2)) = 500 kbps.
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 3;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_13TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = ENABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
}
#endif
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
