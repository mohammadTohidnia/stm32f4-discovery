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
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LINE_BUFFER_SIZE 256

// macros to define the sine signal
#define FAST_SIN_FREQ 1000
#define SLOW_SIN_FREQ 500

#define SAMPLING_RATE 48000
#define AUDIO_BUFFER_LENGTH (SAMPLING_RATE / SLOW_SIN_FREQ)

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

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
const uint8_t ISR_FLAG_RX    = 0x01;  // Received data
const uint8_t ISR_FLAG_TIM10 = 0x02;  // Timer 10 Period elapsed (Not used, beacuse we handled PWM in the interrupt of TIM10)
const uint8_t ISR_FLAG_TIM11 = 0x04;  // Timer 11 Period elapsed

// This is the only variable that we will modify both in the ISR and in the main loop
// It has to be declared volatile to prevent the compiler from optimizing it out.
volatile uint8_t isr_flags = 0;


// Buffer for command
static uint8_t line_ready_buffer[LINE_BUFFER_SIZE]; // Stable buffer for main

// Audio buffer
int16_t buffer_audio[2 * AUDIO_BUFFER_LENGTH];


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

  // Start the audio codec and the sine wave.
  // In the template this was only called after waking up from stop mode
  init_codec_and_play();
  
  // Initialize the accelerometer (the BSP detects LIS3DSH or LIS302DL)
  accelero_ok = (BSP_ACCELERO_Init() == ACCELERO_OK);
  pwm_init();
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
      isr_flags &= ~ISR_FLAG_RX;
      handle_new_line();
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
  // sine signal
  for(int i = 0; i < AUDIO_BUFFER_LENGTH;i++)
  {
    buffer_audio[2 * i] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
    buffer_audio[2 * i + 1] = 10000 * sin(2 * 3.14 * SLOW_SIN_FREQ * i / SAMPLING_RATE);
  }
  cs43l22_play(buffer_audio, 2 * AUDIO_BUFFER_LENGTH);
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

void leds_all_off(void)
{
  HAL_GPIO_WritePin(GPIOD, LED_Green_Pin | LED_Orange_Pin | LED_Red_Pin | LED_Blue_Pin,
                    GPIO_PIN_RESET);
}


/**
* @brief Common reply for commands that are not done yet
*/
static void not_implemented(void)
{
  send_msg("Not implemented yet\r\n");
}


/**
* @brief Go to stop mode
* @retval None
*/
void go_to_stop()

{
  // TODO: Make sure all user LEDS are off
  // To avoid noise during stop mode
  cs43l22_stop();

  // Required otherwise the audio wont work after wakeup
  HAL_I2S_DeInit(&hi2s3);

  // We disable the systick interrupt before going to stop (1ms tick)
  // Otherwise we would be woken up every 1ms
  HAL_SuspendTick();
  leds_all_off();

  HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI);

  // We need to reconfigure the system clock after waking up.
  // After exiting from stop mode, the system clock is reset to the default
  // which is not the same we configure in cubeMx, so we do it as done
  // during the init, by calling SystemClock_Config().
  SystemClock_Config();
  HAL_ResumeTick();

  // Required otherwise the audio wont work after wakeup
  MX_I2S3_Init();

  init_codec_and_play();
}



/* ---------------- PWM helpers ---------------- */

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
}

/**
* @brief send the current PWM settings to the PC
*/
void pwm_report(void)
{
  char msg[64];
  // Frequency in hundredths of Hz, to print 2 decimals without using float
  uint32_t centi_hz = (PWM_TICK_HZ * 100U) / pwm_period_ticks;

  snprintf(msg, sizeof(msg), "PWM: freq %lu.%02lu Hz, duty %u%%\r\n",
           centi_hz / 100, centi_hz % 100, (unsigned)PWM_DUTIES[pwm_duty_idx]);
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

/**
* @brief [Step 3] Timer period elapsed callback (called by HAL in interrupt context)
*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM10)
  {
    // PWM (guide 1.4.1): time-critical, so it is done here and not in the main loop.
    // 1) switch to the other phase
    pwm_level = !pwm_level;
    // 2) drive LED BLINK (Step 4 will do this only in PWM mode)
    led_blink_write(pwm_level);
    // 3) the new ARR sets how long the phase that just started will last.
    //    CNT has just restarted from 0, so it is always below the new ARR.
    __HAL_TIM_SET_AUTORELOAD(htim, (pwm_level ? pwm_on_ticks : pwm_off_ticks) - 1);
  }
}

// ---------------------- command handlers ----------------------------------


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



void cmd_standby(void)    { not_implemented(); }  
void cmd_pwmman(void)     { not_implemented(); }  
void cmd_ledpwm(void)     { not_implemented(); }  
void cmd_ledman(void)     { not_implemented(); }  
void cmd_ledon(void)      { not_implemented(); }  
void cmd_ledoff(void)     { not_implemented(); }  
void cmd_accon(void)      { not_implemented(); }  
void cmd_accoff(void)     { not_implemented(); }  
void cmd_mute(void)       { not_implemented(); }  
void cmd_unmute(void)     { not_implemented(); }  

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
