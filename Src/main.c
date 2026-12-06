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
#include "dma.h"
#include "i2c.h"
#include "i2s.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include "cs43l22.h"
#include "math.h"

#include "stm32f4_discovery.h"
#include "stm32f4_discovery_accelerometer.h"
#include <string.h> // to use memcpy, strlen, strcmp 
#include <stdio.h>  // to use sprintf
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// One entry of the command table: the text sent by the PC
// and the function that executes it
typedef struct
{
  const char *name;
  void (*handler)(void);
} command_t;


// Who controls LED BLINK
typedef enum
{
  LED_MODE_PWM = 0,  // LED follows the PWM signal (TIM10 interrupt)
  LED_MODE_MANUAL    // LED controlled by ledon/ledoff commands and the user button
} led_mode_t;

// State of the manual PWM frequency setting (pwmman command)
typedef enum
{
  PWMMAN_IDLE = 0,    // not active
  PWMMAN_WAIT_PRESS,  // "pwmman" received, waiting for the button press
  PWMMAN_MEASURING    // button held down, TIM2 is counting
} pwmman_state_t;


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256


// Size of the buffer used to send messages to the PC
#define TX_BUFFER_SIZE 128

// TIM10 counts at 10 kHz (168 MHz / 16800) -> 1 tick = 0.1 ms
#define PWM_TICK_HZ 10000U

// Min 2 ticks: ARR = ticks - 1 must not be 0 (with ARR = 0 the timer stops counting).
// Max 65536 ticks: TIM10 is 16-bit, so ARR can be at most 65535 (6.5 s)
#define PWM_MIN_PHASE_TICKS 2U
#define PWM_MAX_PHASE_TICKS 65536U

#define PWM_NUM_FREQS  3
#define PWM_NUM_DUTIES 3

// Defining deboune interval
#define BUTTON_DEBOUNCE_MS 30U



// Audio
// Real I2S sampling rate: CubeMX asks for 48 kHz, but with a 96 MHz I2S clock
// the closest it can produce is 46.875 kHz 
#define AUDIO_FS_HZ      46875U
// Stereo frames (L+R pairs) in the circular DMA buffer.
// 46875 / 1875 = 25 -> the buffer holds a whole number of periods
// of any multiple of 25 Hz, so the loop has no jump (no buzz)
#define AUDIO_FRAMES     1875U
#define AUDIO_STEP_HZ    (AUDIO_FS_HZ / AUDIO_FRAMES)  // 25 Hz resolution
// 1 Hz of PWM -> 1000 Hz of audio
#define AUDIO_SCALE      1000U
// Limits of the audio frequency (pwmman can give very long/short periods)
#define AUDIO_MIN_HZ     100U
#define AUDIO_MAX_HZ     8000U
#define AUDIO_AMPLITUDE  10000.0f
#define TWO_PI_F         6.28318530718f


// The 3 LEDs used by the accelerometer (all on port D)
#define ACC_LEDS_MASK (LED_Green_Pin | LED_Orange_Pin | LED_Red_Pin)

// Limits for the period measured by pwmman, in 0.1 ms ticks.
// TIM2 counts at 10 kHz (84 MHz / 8400), the same tick as TIM10,
// so the measured count is directly the new PWM period
#define PWMMAN_MIN_TICKS  500U    // 50 ms -> 20 Hz
#define PWMMAN_MAX_TICKS  80000U  // 8 s   -> 0.125 Hz (75% ON = 6 s, below TIM10's 6.5 s limit)


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed (Not used, beacuse we handled PWM in the interrupt of TIM10)
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed
const uint8_t ISR_FLAG_BUTTON = 0x08;  // User button pressed or released

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;


// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// Audio buffer
// Audio buffer:  AUDIO_FRAMES stereo frames (L, R, L, R, ...)
int16_t buffer_audio[2 * AUDIO_FRAMES];

//  Number of sine periods currently in buffer_audio (0 = not filled yet).
// Audio frequency = audio_periods * AUDIO_STEP_HZ
static uint32_t audio_periods = 0;

//  1 if the user sent "mute"
static uint8_t audio_muted = 0;


// Needed by send_msg() to check whether USB is ready / busy
extern USBD_HandleTypeDef hUsbDeviceFS;

//Buffer used by send_message()
static uint8_t tx_buffer[TX_BUFFER_SIZE];

// 1 if the accelerometer was initialized correctly
static uint8_t accelero_ok = 0;


// Possible PWM periods in timer ticks: slow 1 Hz, medium 2 Hz, fast 4 Hz
static const uint32_t PWM_PERIODS[PWM_NUM_FREQS] = {10000, 5000, 2500};

// Possible PWM duty cycles in percent
static const uint8_t PWM_DUTIES[PWM_NUM_DUTIES] = {25, 50, 75};

// Current PWM settings (only used in the main loop)
static uint8_t  pwm_freq_idx = 0;      // index in PWM_PERIODS (start: 1 Hz)
static uint8_t  pwm_duty_idx = 1;      // index in PWM_DUTIES  (start: 50%)
static uint32_t pwm_period_ticks = 0;  // current period; also set by pwmman

// Shared between main loop and TIM10 interrupt -> volatile
static volatile uint32_t pwm_on_ticks  = 0;  // duration of the HIGH phase
static volatile uint32_t pwm_off_ticks = 0;  // duration of the LOW phase
static volatile uint8_t  pwm_level     = 0;  // current PWM output: 1 = HIGH (LED ON)


// LED BLINK mode. Read by the TIM10 interrupt -> volatile
static volatile led_mode_t led_mode = LED_MODE_PWM;

// LED BLINK state in manual mode (1 = ON)
static uint8_t led_manual_state = 0;

// Debounced state of the user button (1 = pressed) and time of last accepted edge
static uint8_t  button_state = 0;
static uint32_t button_last_edge_ms = 0;


// 1 when accelerometer readings are enabled (TIM11 running)
static uint8_t acc_enabled = 0;

// Last accelerometer reading in mg: [0] = X, [1] = Y, [2] = Z
static int16_t acc_xyz[3] = {0, 0, 0};

// LED associated with each axis: X = green, Y = orange, Z = red
static const uint16_t ACC_LED_PINS[3] = {LED_Green_Pin, LED_Orange_Pin, LED_Red_Pin};


// Current state of pwmman (only used in the main loop)
static pwmman_state_t pwmman_state = PWMMAN_IDLE;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

// Interrupt handlers
void handle_new_line();

// Commands
void go_to_stop();

// Helper functions
void init_codec_and_play();

// Send a message to the PC, using the tx_buffer
void send_msg(const char *msg);
void leds_all_off(void);

// We define one function per command 
void cmd_stop(void);
void cmd_standby(void);
void cmd_changefreq(void);
void cmd_changedut(void);
void cmd_pwmman(void);
void cmd_ledpwm(void);
void cmd_ledman(void);
void cmd_ledon(void);
void cmd_ledoff(void);
void cmd_accon(void);
void cmd_accoff(void);
void cmd_mute(void);
void cmd_unmute(void);
void cmd_help(void);

// PWM helpers
void pwm_init(void);
void pwm_apply(void);
void pwm_report(void);
void led_blink_write(uint8_t on);


// LED modes and user button
void led_manual_set(uint8_t on);
void handle_button(void);
void on_button_press(void);
void on_button_release(void);
void clear_isr_flag(uint8_t flag);


// Audio
void audio_update_freq(void);
uint32_t audio_freq_hz(void);

// Accelerometer
void acc_start(void);
void acc_stop(void);
void acc_leds_show(int8_t axis);
void handle_timer11(void);
void cmd_accval(void);

// Wait until the last USB message is completely sent
void send_wait_done(uint32_t timeout_ms);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


// Command table. handle_new_line() searches this table.
static const command_t commands[] =
{
  {"stop",       cmd_stop},
  {"standby",    cmd_standby},
  {"changefreq", cmd_changefreq},
  {"changedut",  cmd_changedut},
  {"pwmman",     cmd_pwmman},
  {"ledpwm",     cmd_ledpwm},
  {"ledman",     cmd_ledman},
  {"ledon",      cmd_ledon},
  {"ledoff",     cmd_ledoff},
  {"accon",      cmd_accon},
  {"accoff",     cmd_accoff},
  {"mute",       cmd_mute},
  {"unmute",     cmd_unmute},
  {"help",       cmd_help},
  {"accval",     cmd_accval},   // extra command: print last X/Y/Z reading
};
#define NUM_COMMANDS (sizeof(commands) / sizeof(commands[0]))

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
  MX_I2C1_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  /* USER CODE BEGIN 2 */
  // All user LEDs start OFF
  leds_all_off();
  pwm_init();
  // Start the audio codec and the sine wave.
  // In the template this was only called after waking up from stop mode
  init_codec_and_play();
  
  // Initialize the accelerometer (the BSP detects LIS3DSH or LIS302DL)
  accelero_ok = (BSP_ACCELERO_Init() == ACCELERO_OK);
  // Start periodic accelerometer readings (every 10 ms, TIM11)
  if (accelero_ok){
    acc_start();
  }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // We check if that there are NO interrupts pending before going into sleep
    if (isr_flags == 0)
    {
      // Go to sleep, waiting for interrupt (WFI).
      HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);
    }

    // This is needed for the UART transmission
    if (isr_flags & ISR_FLAG_RX)
    {
      clear_isr_flag(ISR_FLAG_RX);
      handle_new_line();
    }

    if (isr_flags & ISR_FLAG_BUTTON)
    {
      clear_isr_flag(ISR_FLAG_BUTTON);
      handle_button();
    }

    // 10 ms elapsed: read the accelerometer and update the LEDs
    if (isr_flags & ISR_FLAG_TIM11)
    {
      clear_isr_flag(ISR_FLAG_TIM11);
      handle_timer11();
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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

// All of this is used to manage commands from serial interface
static uint8_t line_buffer[LINE_BUFFER_SIZE];
static uint32_t line_len = 0;
void CDC_ReceiveCallBack(uint8_t *buf, uint32_t len)
{
  // Prevent overflow, does not handle the command
  if (line_len + len >= LINE_BUFFER_SIZE)
  {
    line_len = 0;
    return;
  }

  // Append received chunk
  memcpy(&line_buffer[line_len], buf, len);
  line_len += len;

  // Process all complete lines
  while (1)
  {
    // Look for '\n' or '\r' inside line_buffer
    uint8_t *line_feed = memchr(line_buffer, '\n', line_len);
    if (line_feed == NULL){
      line_feed = memchr(line_buffer, '\r', line_len);
      if (line_feed == NULL)
      break;
    }

    // Replace \n or \r by terminator
    *line_feed = '\0';

    // Remove optional '\r' in case input was \r\n
    if (line_feed > line_buffer && *(line_feed - 1) == '\r')
    *(line_feed - 1) = '\0';

    uint32_t processed = (line_feed + 1) - line_buffer;

    // Signal the main that there is a new line ready to be checked
    memcpy(line_ready_buffer, line_buffer, processed);
    isr_flags |= ISR_FLAG_RX;

    // Move leftover bytes to start
    line_len -= processed;
    memmove(line_buffer, line_buffer + processed, line_len);
  }
}

/**
* @brief  Handle possible new command
* @retval None
*/
void handle_new_line()
{
  // Check empty commands
  if (line_ready_buffer[0] == '\0')
  {
    return;
  }

  // search commands table to find the matching command
  for (size_t i = 0; i < NUM_COMMANDS; i++)
  {
    if (strcmp((const char *)line_ready_buffer, commands[i].name) == 0)
    {
      // Found the command, execute it
      commands[i].handler();
      return;
    }
  }

  // If we reach here, the command was not found
  send_msg("Unknown command. Type 'help' for available commands. \r\n");

}

void init_codec_and_play()
{
  cs43l22_init();
  cs43l22_play(buffer_audio, 2 * AUDIO_FRAMES);  // size = number of 16-bit samples

  // cs43l22_play() always unmutes the codec: restore the user's choice
  // (important after waking up from stop mode)
  if (audio_muted)
  {
    cs43l22_mute();
  }
}


/**
* @brief Send a text message to the PC over USB CDC.
* Waits (max 50 ms) for the previous message to finish, copies the text
* into tx_buffer and starts the transmission.
*/
void send_msg(const char *msg)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

  // USB not connected/configured yet: CDC_Transmit_FS() would crash
  // (it uses hcdc without checking for NULL), so we just skip the message
  if (hcdc == NULL)
  {
    return;
  }

  // Wait until the previous transmission is finished, otherwise
  // CDC_Transmit_FS() returns USBD_BUSY and the message is lost
  uint32_t start = HAL_GetTick();
  while (hcdc->TxState != 0)
  {
    if (HAL_GetTick() - start > 50)
    {
      return; // timeout: the host is not reading, give up
    }
  }

  uint16_t len = strlen(msg);
  if (len > TX_BUFFER_SIZE)
  {
    len = TX_BUFFER_SIZE;
  }
  memcpy(tx_buffer, msg, len);
  CDC_Transmit_FS(tx_buffer, len);
}

/**
* @brief Wait (max timeout_ms) until the last USB transmission is finished.
* Needed before stop/standby: there the USB clock stops, and a message
* still in progress would be lost.
*/
void send_wait_done(uint32_t timeout_ms)
{
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if (hcdc == NULL)
  {
    return;  // USB not connected
  }
  uint32_t start = HAL_GetTick();
  while ((hcdc->TxState != 0) && (HAL_GetTick() - start < timeout_ms))
  {
  }
}


void leds_all_off(void)
{
  HAL_GPIO_WritePin(GPIOD, LED_Green_Pin | LED_Orange_Pin | LED_Red_Pin | LED_Blue_Pin,
                    GPIO_PIN_RESET);
}


/**
* @brief Go to stop mode
* Completed: message to the PC, USB disconnect/reconnect, pwmman cancel,
* LED BLINK restore, wake-up press ignored, low-power regulator.
* @retval None
*/
void go_to_stop()
{
  // Tell the PC, and wait until the message is really sent:
  // in stop mode the USB clock is stopped
  send_msg("Entering STOP mode: press the USER button to wake up\r\n");
  send_wait_done(100);

  // Cancel a pending pwmman: the wake-up press must not start a measurement
  if (pwmman_state != PWMMAN_IDLE)
  {
    HAL_TIM_Base_Stop(&htim2);
    pwmman_state = PWMMAN_IDLE;
  }

  // [Step 2] All user LEDs off before stop mode
  leds_all_off();

  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // Disconnect USB cleanly (the PC sees the board as unplugged).
  // Without this, the host resets the port while we sleep and the USB
  // stack misses it, so the serial connection would not work after wake-up
  USBD_DeInit(&hUsbDeviceFS);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();

  // PWR_STOPENTRY_WFI is the correct macro for stop mode (the template used
  // PWR_SLEEPENTRY_WFI: same value, but meant for sleep mode).
  // Low-power regulator: lower consumption in stop, slightly longer wake-up
  HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

  // ---------- Woken up by the user button (EXTI0) ----------
  // The EXTI callback has already run here, so ISR_FLAG_BUTTON is set

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // Reconnect USB: the PC enumerates the board again (same COM port).
  // Also drop any half-received command from before the stop
  MX_USB_DEVICE_Init();
  line_len = 0;

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  // Restart audio (init_codec_and_play() also restores the mute state, Step 5)
  init_codec_and_play();

  // Restore LED BLINK according to its mode
  __disable_irq();
  if (led_mode == LED_MODE_PWM)
  {
    led_blink_write(pwm_level);
  }
  else
  {
    led_blink_write(led_manual_state);
  }
  __enable_irq();
  // The accelerometer LEDs come back by themselves at the next 10 ms reading
  // (TIM11 was only frozen during stop and keeps running now)

  // Ignore the wake-up press: set the debounced state to the real
  // pin level, so handle_button() sees "no change" for this press.
  // Its release will then be a normal release, which does nothing.
  button_state = (HAL_GPIO_ReadPin(B1_USER_GPIO_Port, B1_USER_Pin) == GPIO_PIN_SET);
  button_last_edge_ms = HAL_GetTick();
  clear_isr_flag(ISR_FLAG_BUTTON);
}



/* ------------------------------------------ PWM helpers --------------------------------------------- */

/**
* @brief Turn LED BLINK (blue LED) ON or OFF
*/
void led_blink_write(uint8_t on)
{
  HAL_GPIO_WritePin(LED_Blue_GPIO_Port, LED_Blue_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
* @brief Compute ON/OFF durations from the current period and duty,
*        and apply them to TIM10 immediately.
*        This is the ONLY function that changes the PWM timing
*        (Step 5 will also update the audio frequency from here).
*/
void pwm_apply(void)
{
  uint32_t on  = pwm_period_ticks * PWM_DUTIES[pwm_duty_idx] / 100;
  uint32_t off = pwm_period_ticks - on;

  // Keep both phases inside the limits the 16-bit timer can handle
  if (on  < PWM_MIN_PHASE_TICKS) on  = PWM_MIN_PHASE_TICKS;
  if (on  > PWM_MAX_PHASE_TICKS) on  = PWM_MAX_PHASE_TICKS;
  if (off < PWM_MIN_PHASE_TICKS) off = PWM_MIN_PHASE_TICKS;
  if (off > PWM_MAX_PHASE_TICKS) off = PWM_MAX_PHASE_TICKS;

  // Critical section: the TIM10 interrupt must not run while we update
  // on/off/ARR/CNT, otherwise it could use half-updated values
  __disable_irq();
  pwm_on_ticks  = on;
  pwm_off_ticks = off;
  // Restart the current phase with its new duration. Resetting CNT to 0
  // guarantees CNT < ARR; otherwise, if CNT were already above the new ARR,
  // the counter would run up to 65535 before wrapping (up to 6.5 s glitch)
  __HAL_TIM_SET_AUTORELOAD(&htim10, (pwm_level ? on : off) - 1);
  __HAL_TIM_SET_COUNTER(&htim10, 0);
  __enable_irq();

  // The audio frequency follows the PWM frequency
  audio_update_freq();
}

/**
* @brief send the current PWM settings to the PC
*/
void pwm_report(void)
{
  char msg[80];
  // Frequency in hundredths of Hz, to print 2 decimals without using float
  uint32_t centi_hz = (PWM_TICK_HZ * 100U) / pwm_period_ticks;

  snprintf(msg, sizeof(msg), "PWM: freq %lu.%02lu Hz, duty %u%%, audio %lu Hz\r\n",
           centi_hz / 100, centi_hz % 100, (unsigned)PWM_DUTIES[pwm_duty_idx],
           audio_freq_hz());
  send_msg(msg);
}

/**
* @brief Initial PWM configuration and start of TIM10
*/
void pwm_init(void)
{
  pwm_period_ticks = PWM_PERIODS[pwm_freq_idx];

  // Start with the HIGH phase: LED ON
  pwm_level = 1;
  led_blink_write(1);
  pwm_apply();

  // Clear a possible pending update flag left by the timer initialization,
  // so the first interrupt comes after a full ON phase and not immediately
  __HAL_TIM_CLEAR_FLAG(&htim10, TIM_FLAG_UPDATE);
  HAL_TIM_Base_Start_IT(&htim10);
}
// ------------------------------------------ END of PWM helpers ---------------------------------------------


/* ------------------------------ Audio Helpers ------------------------------------- */

/**
* @brief Actua l audio frequency in Hz (multiple of AUDIO_STEP_HZ)
*/
uint32_t audio_freq_hz(void)
{
  return audio_periods * AUDIO_STEP_HZ;
}

/**
* @brief Compu te the audio frequency from the PWM period and,
*        if it changed, rewrite the sine in buffer_audio.
* The DMA keeps running: the buffer length never changes, only its content.
*/
void audio_update_freq(void)
{
  if (pwm_period_ticks == 0)
  {
    return;  // PWM not configured yet
  }

  // Wanted audio frequency = PWM frequency * 1000 = (10000 / period) * 1000
  uint32_t f = (PWM_TICK_HZ * AUDIO_SCALE) / pwm_period_ticks;
  if (f < AUDIO_MIN_HZ) f = AUDIO_MIN_HZ;
  if (f > AUDIO_MAX_HZ) f = AUDIO_MAX_HZ;

  // Whole number of periods in the buffer (rounded to the nearest 25 Hz)
  uint32_t periods = (f + AUDIO_STEP_HZ / 2) / AUDIO_STEP_HZ;
  if (periods == audio_periods)
  {
    return;  // same tone as now (e.g. only the duty cycle changed)
  }
  audio_periods = periods;

  for (uint32_t i = 0; i < AUDIO_FRAMES; i++)
  {
    // Position inside the current period, kept in [0, AUDIO_FRAMES) for float precision
    uint32_t phase = (periods * i) % AUDIO_FRAMES;
    int16_t sample = (int16_t)(AUDIO_AMPLITUDE *
                               sinf(TWO_PI_F * (float)phase / (float)AUDIO_FRAMES));
    buffer_audio[2 * i]     = sample;  // left channel
    buffer_audio[2 * i + 1] = sample;  // right channel
  }
}

// ------------------------------------------ END of Audio Helpers ---------------------------------------------


// ------------------------------------------ ISRs ---------------------------------------------


/**
* @brief Timer period elapsed callback (called by HAL in interrupt context)
*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  
  if (htim->Instance == TIM10)
  {
    // PWM (guide 1.4.1): time-critical, so it is done here and not in the main loop.
    // 1) switch to the other phase
    pwm_level = !pwm_level;
    // 2) drive LED BLINK according to the mode
    if (led_mode == LED_MODE_PWM)
    {
      led_blink_write(pwm_level);
    }
    // 3) the new ARR sets how long the phase that just started will last.
    //    CNT has just restarted from 0, so it is always below the new ARR.
    __HAL_TIM_SET_AUTORELOAD(htim, (pwm_level ? pwm_on_ticks : pwm_off_ticks) - 1);
  }
  // TIM11: 10 ms tick for the accelerometer. Only set the flag,
  // the SPI reading is done in the main loop (guide section 1.3)
  else if (htim->Instance == TIM11)
  {
    isr_flags |= ISR_FLAG_TIM11;
  }
}


/**
* @brief  EXTI callback (interrupt context): only set the flag
*/
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == B1_USER_Pin)
  {
    isr_flags |= ISR_FLAG_BUTTON;
  }
}



// ------------------------------------------ END oF ISRs ---------------------------------------------


// ------------------------------------------ LED modes and user button ---------------------------------------------


/**
* @brief Clear one bit of isr_flags safely.
* "isr_flags &= ~flag" is a read-modify-write (3 instructions). If an interrupt
* sets another flag between our read and our write, our write would erase it
* and that interrupt would be lost. Disabling interrupts makes it atomic.
*/
void clear_isr_flag(uint8_t flag)
{
  __disable_irq();
  isr_flags &= ~flag;
  __enable_irq();
}

/**
* @brief Set LED BLINK in manual mode and remember its state
*/
void led_manual_set(uint8_t on)
{
  led_manual_state = on;
  led_blink_write(on);
}


/**
* @brief Main-loop handling of a button edge, with debouncing.
* Reads the real pin level and generates one "press" or "release" event
* only when the level really changed and the previous accepted edge is
* older than BUTTON_DEBOUNCE_MS.
*/
void handle_button(void)
{
  // The button connects PA0 to VDD: pressed = HIGH
  uint8_t level = (HAL_GPIO_ReadPin(B1_USER_GPIO_Port, B1_USER_Pin) == GPIO_PIN_SET);
  uint32_t now = HAL_GetTick();

  // Too close to the last accepted edge: it is a bounce, ignore it
  if (now - button_last_edge_ms < BUTTON_DEBOUNCE_MS)
  {
    return;
  }

  // No real change of state (e.g. we read the pin in the middle of a bounce)
  if (level == button_state)
  {
    return;
  }

  button_last_edge_ms = now;
  button_state = level;

  if (level)
  {
    on_button_press();
  }
  else
  {
    on_button_release();
  }
}

/**
* @brief Called once per real button press
*/
void on_button_press(void)
{
    // pwmman has priority over the manual LED toggle:
  // start measuring how long the button is held
  if (pwmman_state == PWMMAN_WAIT_PRESS)
  {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    HAL_TIM_Base_Start(&htim2);  // no interrupt needed, we only read CNT
    pwmman_state = PWMMAN_MEASURING;
    send_msg("pwmman: measuring... release the button\r\n");
    return;
  }

  if (led_mode == LED_MODE_MANUAL)
  {
    led_manual_set(!led_manual_state);  // toggle LED BLINK
    send_msg(led_manual_state ? "Button: LED BLINK ON\r\n" : "Button: LED BLINK OFF\r\n");
  }
}

/**
* @brief Called once per real button release
*/
void on_button_release(void)
{
  //Only meaningful while pwmman is measuring
  if (pwmman_state != PWMMAN_MEASURING)
  {
    return;
  }

  // Elapsed time in 0.1 ms ticks (TIM2 is 32-bit: no overflow for ~119 hours)
  uint32_t ticks = __HAL_TIM_GET_COUNTER(&htim2);
  HAL_TIM_Base_Stop(&htim2);
  pwmman_state = PWMMAN_IDLE;

  char msg[64];
  snprintf(msg, sizeof(msg), "pwmman: button held %lu.%lu ms\r\n", ticks / 10, ticks % 10);
  send_msg(msg);

  // Keep the period inside what the PWM (16-bit TIM10) can generate
  if (ticks < PWMMAN_MIN_TICKS)
  {
    ticks = PWMMAN_MIN_TICKS;
    send_msg("pwmman: too short, using 50 ms\r\n");
  }
  else if (ticks > PWMMAN_MAX_TICKS)
  {
    ticks = PWMMAN_MAX_TICKS;
    send_msg("pwmman: too long, using 8 s\r\n");
  }

  // The held time becomes the new PWM period (same 10 kHz tick as TIM10).
  // pwm_apply() also updates the audio frequency
  pwm_period_ticks = ticks;
  pwm_apply();
  pwm_report();
}


// ------------------------------------------ END of LED modes and user button ---------------------------------------------


/* ----------------------------------- Accelerometer ---------------------------------------- */

/**
* @brief  Light only the LED of the given axis (0 = X, 1 = Y, 2 = Z).
*        axis = -1 turns all 3 accelerometer LEDs off.
*/
void acc_leds_show(int8_t axis)
{
  HAL_GPIO_WritePin(LED_Green_GPIO_Port, ACC_LEDS_MASK, GPIO_PIN_RESET);
  if (axis >= 0)
  {
    HAL_GPIO_WritePin(LED_Green_GPIO_Port, ACC_LED_PINS[axis], GPIO_PIN_SET);
  }
}

/**
* @brief  Start the 10 ms readings
*/
void acc_start(void)
{
  acc_enabled = 1;
  __HAL_TIM_SET_COUNTER(&htim11, 0);
  __HAL_TIM_CLEAR_FLAG(&htim11, TIM_FLAG_UPDATE);  // no immediate stale interrupt
  HAL_TIM_Base_Start_IT(&htim11);
}

/**
* @brief  Stop the readings and turn the accelerometer LEDs off
*/
void acc_stop(void)
{
  HAL_TIM_Base_Stop_IT(&htim11);
  acc_enabled = 0;
  // A TIM11 interrupt may have set the flag just before we stopped the timer:
  // clear it, otherwise the main loop would do one more reading and light an LED again
  clear_isr_flag(ISR_FLAG_TIM11);
  acc_leds_show(-1);
}

/**
* @brief  Every 10 ms (main loop): read X/Y/Z and light the LED
*        of the axis with the highest absolute value
*/
void handle_timer11(void)
{
  if (!acc_enabled)
  {
    return;
  }

  BSP_ACCELERO_GetXYZ(acc_xyz);

  int8_t  axis = -1;  // -1 = no LED (all values are 0)
  int32_t max  = 0;
  for (int8_t i = 0; i < 3; i++)
  {
    // int32_t: abs(-32768) does not fit in an int16_t
    int32_t a = (acc_xyz[i] < 0) ? -(int32_t)acc_xyz[i] : acc_xyz[i];
    if (a > max)
    {
      max  = a;
      axis = i;
    }
  }

  acc_leds_show(axis);
}


// ----------------------------------- END of Accelerometer ----------------------------------------

// -------------------------------------------- command handlers -------------------------------------------------------


/**
* @brief Command: go to the next PWM frequency (slow -> medium -> fast)
*/
void cmd_changefreq(void)
{
  pwm_freq_idx = (pwm_freq_idx + 1) % PWM_NUM_FREQS;
  pwm_period_ticks = PWM_PERIODS[pwm_freq_idx];
  pwm_apply();
  pwm_report();
}

/**
* @brief Command: go to the next PWM duty cycle (25 -> 50 -> 75 %)
*/
void cmd_changedut(void)
{
  pwm_duty_idx = (pwm_duty_idx + 1) % PWM_NUM_DUTIES;
  pwm_apply();
  pwm_report();
}

void cmd_stop(void)       
{
   go_to_stop(); 
}

void cmd_ledpwm(void)     
{
  // Critical section: the TIM10 ISR must not toggle pwm_level between
  // setting the mode and copying pwm_level to the LED
  __disable_irq();
  led_mode = LED_MODE_PWM;
  led_blink_write(pwm_level);  // show the current PWM level immediately
  __enable_irq();

  send_msg("LED BLINK: PWM mode\r\n"); 
}


void cmd_ledman(void)
{
  // First change the mode: from now on the TIM10 ISR does not touch the LED
  led_mode = LED_MODE_MANUAL;

  // Keep the LED as it is right now, so there is no visible jump
  led_manual_state = (HAL_GPIO_ReadPin(LED_Blue_GPIO_Port, LED_Blue_Pin) == GPIO_PIN_SET);

  send_msg(led_manual_state ? "LED BLINK: manual mode (ON)\r\n"
                            : "LED BLINK: manual mode (OFF)\r\n");
}


/**
* @brief  Command: turn LED BLINK ON (manual mode only)
*/
void cmd_ledon(void)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    send_msg("Error: LED BLINK is in PWM mode, send 'ledman' first\r\n");
    return;
  }
  led_manual_set(1);
  send_msg("LED BLINK: ON\r\n");
}

/**
* @brief  Command: turn LED BLINK OFF (manual mode only)
*/
void cmd_ledoff(void)
{
  if (led_mode != LED_MODE_MANUAL)
  {
    send_msg("Error: LED BLINK is in PWM mode, send 'ledman' first\r\n");
    return;
  }
  led_manual_set(0);
  send_msg("LED BLINK: OFF\r\n");
}

/**
* @brief  Command: mute the audio signal
*/
void cmd_mute(void)
{
  audio_muted = 1;
  if (cs43l22_mute() != HAL_OK)
  {
    send_msg("Error: audio codec not responding (I2C)\r\n");
    return;
  }
  send_msg("Audio: muted\r\n");
}

/**
* @brief  Command: un-mute the audio signal
*/
void cmd_unmute(void)
{
  audio_muted = 0;
  if (cs43l22_unmute() != HAL_OK)
  {
    send_msg("Error: audio codec not responding (I2C)\r\n");
    return;
  }
  send_msg("Audio: unmuted\r\n");
}


/**
* @brief Command: enable accelerometer readings
*/
void cmd_accon(void)
{
  if (!accelero_ok)
  {
    send_msg("Error: accelerometer not available (init failed)\r\n");
    return;
  }
  if (acc_enabled)
  {
    send_msg("Accelerometer: already ON\r\n");
    return;
  }
  acc_start();
  send_msg("Accelerometer: ON\r\n");
}

/**
* @brief Command: disable accelerometer readings
*/
void cmd_accoff(void)
{
  acc_stop();
  send_msg("Accelerometer: OFF\r\n");
}

/**
* @brief Extra command: print the last reading (in mg)
*/
void cmd_accval(void)
{
  char msg[64];
  if (!acc_enabled)
  {
    send_msg("Accelerometer is OFF\r\n");
    return;
  }
  snprintf(msg, sizeof(msg), "ACC [mg]: X=%d Y=%d Z=%d\r\n",
           acc_xyz[0], acc_xyz[1], acc_xyz[2]);
  send_msg(msg);
}

/**
* @brief Command: set the PWM period by holding the user button
*/
void cmd_pwmman(void)
{
  // If a measurement was already running, cancel it and start again
  HAL_TIM_Base_Stop(&htim2);
  pwmman_state = PWMMAN_WAIT_PRESS;
  send_msg("pwmman: hold the user button for the desired PWM period\r\n");
}

/**
* @brief Command: enter standby mode (wake up with the RESET button)
*/
void cmd_standby(void)
{
  send_msg("Entering STANDBY mode: press RESET to wake up\r\n");
  send_wait_done(100);

  leds_all_off();

  // Mute and power down the codec output, to avoid noise while
  // the MCU pins become floating in standby
  cs43l22_stop();

  // Stop the periodic interrupt sources: if an interrupt is pending
  // exactly when WFI runs, the MCU does not enter standby and WFI just returns
  HAL_SuspendTick();
  HAL_TIM_Base_Stop_IT(&htim10);
  HAL_TIM_Base_Stop_IT(&htim11);

  // Clear the wake-up flag: if it is still set from an earlier event,
  // the MCU would leave standby immediately
  __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);

  // Retry until standby is really entered (e.g. a USB interrupt arrived)
  while (1)
  {
    HAL_PWR_EnterSTANDBYMode();
  }
  // Never reached: waking up from standby is a reset

  HAL_PWR_EnterSTANDBYMode();

  // Never reached: waking up from standby is a reset,
  // the program restarts from main() with all variables re-initialized
}

 


/**
* @brief [Step 2] Print the list of available commands
*/
void cmd_help(void)
{
  send_msg("Available commands:\r\n");
  for (uint32_t i = 0; i < NUM_COMMANDS; i++)
  {
    send_msg("  ");
    send_msg(commands[i].name);
    send_msg("\r\n");
  }
  if (!accelero_ok)
  {
    send_msg("WARNING: accelerometer init failed\r\n");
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
