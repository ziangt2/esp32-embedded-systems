/**
 * @file finalProject.ino
 * @brief Smart Pet Feeding System using FreeRTOS.
 * 
 * This system detects pet presence with an ultrasonic sensor, 
 * dispenses food with a stepper motor, and allows manual feeding 
 * via a button. An LCD and LED provide user feedback. 
 * Tasks are managed with FreeRTOS using queues and timers for 
 * concurrency and synchronization.
 * 
 * @authors
 * - Andrew Tan
 * - Hanjing Fang
 * 
 * @date 2025-08-13
 */

// ========== Includes ==========
#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/queue.h"

// ========== Macros ==========
/** @def PIN_US_TRIG Trigger pin for HC-SR04 ultrasonic sensor */
#define PIN_US_TRIG 4 // trigger pin for HC-SR04
/** @def PIN_US_ECHO Echo pin for HC-SR04 ultrasonic sensor */
#define PIN_US_ECHO 5 // echo pin for HC-SR04
// Stepper motor
/** @def PIN_STP_IN1 Stepper motor ULN2003 IN1 */
#define PIN_STP_IN1 14 // ULN2003 IN1
/** @def PIN_STP_IN2 Stepper motor ULN2003 IN2 */
#define PIN_STP_IN2 15 // ULN2003 IN2
/** @def PIN_STP_IN3 Stepper motor ULN2003 IN3 */
#define PIN_STP_IN3 16 // ULN2003 IN3
/** @def PIN_STP_IN4 Stepper motor ULN2003 IN4 */
#define PIN_STP_IN4 17 // ULN2003 IN4
/** @def I2C_SDA I2C SDA pin for LCD */
#define I2C_SDA 8
/** @def I2C_SCL I2C SCL pin for LCD */               
#define I2C_SCL 9
/** @def PIN_BUTTON Button pin for manual feeding */
#define PIN_BUTTON 40
/** @def PIN_LED LED pin for activity indicator */
#define PIN_LED 36 // LED

// ========== Global Variables ==========
/** Number of steps for one revolution (360°) */
static const uint32_t ONE_REV_STEPS = 4096; // turn 360°
/** Delay in microseconds for smooth stepper motor rotation */
static const uint16_t STEP_DELAY_US = 732; // delay for smooth turn
/** Threshold distance (mm) for cat detection */
static const uint16_t CAT_THRESH_MM = 400; // sensor threshold to detect cat
/** Cooldown period (ms) to prevent rapid re-feeding */
static const uint32_t COOLDOWN_MS = 5000; // minimum time interval between each turn

/** LCD display instance */
LiquidCrystal_I2C lcd(0x27, 16, 2); // lcd


/**
 * @brief Stepper motor half-step sequence (ULN2003).
 */
const uint8_t STEP_SEQ[8][4] = {
  {1,0,0,0},
  {1,1,0,0},
  {0,1,0,0},
  {0,1,1,0},
  {0,0,1,0},
  {0,0,1,1},
  {0,0,0,1},
  {1,0,0,1}
};

/** Queue for measured distance (mm) from ultrasonic sensor */
QueueHandle_t qPresence; // stores measured distance (mm)
/** Queue for button press events */
QueueHandle_t qBtn; // stores button press (1 = pressed)
/** Queue for motor commands */
QueueHandle_t qCmd; // stores motor command
/** @struct LcdMsg
 *  @brief Struct for LCD messages (two lines of 16 chars).
 */
struct LcdMsg { char l1[17]; char l2[17]; };
/** Queue for LCD messages */
QueueHandle_t qLcd; // stores LCD messages

// Command enum
/** Motor command types */
enum : uint8_t { CMD_NONE=0, CMD_FEED_ONEREV=1 };

// Task Handles
TaskHandle_t  hMotorTask = nullptr;
TaskHandle_t  hDetectTask = nullptr;
TaskHandle_t  hCtrlTask = nullptr;
TaskHandle_t  hLcdTask = nullptr;
TaskHandle_t  hBtnTask = nullptr;
TaskHandle_t  hMCmdTask = nullptr;
static TaskHandle_t hMotorTaskNotify = nullptr; // stores task handle of MotorTask

// Timers Handles
TimerHandle_t tStepTimer = nullptr; // periodic timer for motor stepping
TimerHandle_t tCooldown = nullptr; // one-shot timer for motor cooldown

// States
volatile bool g_motor_active = false; // true while stepping
volatile bool g_can_feed = true; // false during cooldown
volatile uint32_t g_steps_left = 0; // counts down to 0

// ========== Function Prototypes ==========
static inline void stepperWritePhase(const uint8_t s[4]);
static inline void stepperRelease();
static uint32_t measureDistance();
static void stepTimer(TimerHandle_t);
static void cooldown(TimerHandle_t);
static void ButtonsTask(void *arg);
static void MotorTask(void *arg);
static void CatDetectTask(void *arg);
static void ControllerTask(void *arg);
static void LcdTask(void *arg);
static void MotorCmdTask(void *arg);


/**
 * @brief Writes one phase to the stepper motor.
 * @param s Pointer to the 4-element phase array.
 */
static inline void stepperWritePhase(const uint8_t s[4]) {
  digitalWrite(PIN_STP_IN1, s[0]);
  digitalWrite(PIN_STP_IN2, s[1]);
  digitalWrite(PIN_STP_IN3, s[2]);
  digitalWrite(PIN_STP_IN4, s[3]);
}

/**
 * @brief Releases the stepper motor (all pins LOW).
 */
static inline void stepperRelease() {
  digitalWrite(PIN_STP_IN1, LOW);
  digitalWrite(PIN_STP_IN2, LOW);
  digitalWrite(PIN_STP_IN3, LOW);
  digitalWrite(PIN_STP_IN4, LOW);
}

/**
 * @brief Measures distance using ultrasonic sensor.
 * @return Distance in millimeters.
 */
static uint32_t measureDistance() {
  digitalWrite(PIN_US_TRIG, LOW);  
  delayMicroseconds(2);
  // Tigger 10us pulse
  digitalWrite(PIN_US_TRIG, HIGH); 
  delayMicroseconds(10);
  digitalWrite(PIN_US_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_US_ECHO, HIGH, 30000UL); // Measure echo pulse duration
  if (dur == 0) return 5000; // Return max distance if timeout
  return (uint32_t)((float)dur / 5.82f); // Return distance in mm convered from time measurement
}

/**
 * @brief Step timer callback. Steps the motor if active.
 * @param xTimer FreeRTOS timer handle.
 */
static void stepTimer(TimerHandle_t) {
  if (!g_motor_active) return;
  // Turn off motor, timer and LED if all steps are finished
  if (g_steps_left == 0) {
    xTimerStop(tStepTimer, 0);
    g_motor_active = false;
    stepperRelease();
    digitalWrite(PIN_LED, LOW);
    return;
  }
  g_steps_left--;
  xTaskNotifyGive(hMotorTaskNotify); // Continue finishing steps
}

/**
 * @brief Cooldown timer callback. Re-enables feeding.
 * @param xTimer FreeRTOS timer handle.
 */
static void cooldown(TimerHandle_t) { 
  g_can_feed = true; 
}

/**
 * @brief Task: Samples and debounces button input.
 * @param arg Unused parameter.
 */
static void ButtonsTask(void *arg) {
  uint8_t sh = 0xFF;  // Shift-register debouncer
  while (1) {
    sh = (sh << 1) | (digitalRead(PIN_BUTTON) ? 1 : 0);
    // Detects falling edge (button pressed)
    if (sh == 0x80) { 
      uint8_t one = 1;
      xQueueSend(qBtn, &one, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(8)); // Sample at 128Hz
  }
}

/**
 * @brief Task: Performs one half-step on motor when notified.
 * @param arg Unused parameter.
 */
static void MotorTask(void *arg) {
  digitalWrite(PIN_LED, LOW);
  stepperRelease();
  hMotorTaskNotify = xTaskGetCurrentTaskHandle(); // Save task handle so that timer can notify this task
  int idx = 0; // Step sequence index
  while (1) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // Wait for notification
    idx = (idx + 1) & 7; // Cycle through step sequence
    stepperWritePhase(STEP_SEQ[idx]); // Write phase
    delayMicroseconds(STEP_DELAY_US); // Delay between steps
  }
}

/**
 * @brief Task: Detects cat presence using ultrasonic sensor.
 * @param arg Unused parameter.
 */
static void CatDetectTask(void *arg) {
  digitalWrite(PIN_US_TRIG, LOW);

  while (1) {
    // Take 3 samples
    uint16_t d1 = (uint16_t)measureDistance(); 
    vTaskDelay(pdMS_TO_TICKS(5));
    uint16_t d2 = (uint16_t)measureDistance(); 
    vTaskDelay(pdMS_TO_TICKS(5));
    uint16_t d3 = (uint16_t)measureDistance();
    // Sort samples
    if (d1 > d2) { uint16_t t=d1; d1=d2; d2=t; }
    if (d2 > d3) { uint16_t t=d2; d2=d3; d3=t; }
    if (d1 > d2) { uint16_t t=d1; d1=d2; d2=t; }
    uint16_t dmed = d2;
    xQueueSend(qPresence, &dmed, 0); // Send median distance
    vTaskDelay(pdMS_TO_TICKS(6)); // 64Hz cycle
  }
}

/**
 * @brief Task: Controls system logic for auto/manual feeding.
 * @param arg Unused parameter.
 */
static void ControllerTask(void *arg) {
  while (1) {
    // Check button first
    uint8_t btn;
    if (xQueueReceive(qBtn, &btn, 0) == pdTRUE) {
      // Manually release food if motor is not active and not in cooldown
      if (!g_motor_active && g_can_feed) {
        // Send LCD message
        LcdMsg m; 
        snprintf(m.l1, 17, "manual feed,");
        snprintf(m.l2, 17, "food out!");
        xQueueSend(qLcd, &m, 0);
        // Send motor command
        uint8_t cmd = CMD_FEED_ONEREV;
        xQueueSend(qCmd, &cmd, 0);
        // Start cooldown
        g_can_feed = false;
        xTimerChangePeriod(tCooldown, pdMS_TO_TICKS(COOLDOWN_MS), 0);
        xTimerStart(tCooldown, 0);
      }
    }

    // Check cat presence
    uint16_t dist_mm;
    if (xQueueReceive(qPresence, &dist_mm, pdMS_TO_TICKS(10)) == pdTRUE) {
      // Automaticly release food if cat is close enough, motor is not active and not in cooldown
      if (dist_mm <= CAT_THRESH_MM && !g_motor_active && g_can_feed) {
        // Send LCD message
        LcdMsg m; 
        snprintf(m.l1, 17, "cat comes,");
        snprintf(m.l2, 17, "food out!");
        xQueueSend(qLcd, &m, 0);
        // Send motor command
        uint8_t cmd = CMD_FEED_ONEREV;
        xQueueSend(qCmd, &cmd, 0);
        // Start cooldown
        g_can_feed = false;
        xTimerChangePeriod(tCooldown, pdMS_TO_TICKS(COOLDOWN_MS), 0);
        xTimerStart(tCooldown, 0);
      }
    }
  }
}


/**
 * @brief Task: Updates LCD messages at 50Hz.
 * @param arg Unused parameter.
 */
static void LcdTask(void *arg) {
  LcdMsg msg;
  lcd.clear(); 
  lcd.setCursor(0,0); 
  lcd.print("Feeder Ready");
  lcd.setCursor(0,1); 
  lcd.print("Waiting...");
  TickType_t last = xTaskGetTickCount();
  while (1) {
    // Try to get a new message within 20 ms
    if (xQueueReceive(qLcd, &msg, pdMS_TO_TICKS(20)) == pdTRUE) {
      lcd.clear();
      lcd.setCursor(0,0); 
      lcd.print(msg.l1);
      lcd.setCursor(0,1); 
      lcd.print(msg.l2);
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(20)); // Refresh at 50Hz
  }
}

/**
 * @brief Task: Executes motor commands and starts timers.
 * @param arg Unused parameter.
 */
static void MotorCmdTask(void *arg) {
  while (1) {
    uint8_t cmd;
    if (xQueueReceive(qCmd, &cmd, portMAX_DELAY) == pdTRUE) {
      // Start a new round of motor steps if getting the command and motor is not active
      if (cmd == CMD_FEED_ONEREV && !g_motor_active) {
        g_steps_left = ONE_REV_STEPS; // Reset steps left to one revolution (360)
        g_motor_active = true;
        digitalWrite(PIN_LED, HIGH); 
        // Start periodic timer
        xTimerChangePeriod(tStepTimer, pdMS_TO_TICKS(1), 0);
        xTimerStart(tStepTimer, 0);
      }
    }
  }
}

void setup() {
  // Serial monitor setup
  Serial.begin(115200);
  delay(100);

  // LCD setup
  Wire.begin(I2C_SDA, I2C_SCL);
  lcd.init();
  lcd.backlight();

  // Create queues
  qPresence = xQueueCreate(8, sizeof(uint16_t));
  qBtn = xQueueCreate(8, sizeof(uint8_t));
  qCmd = xQueueCreate(4, sizeof(uint8_t));
  qLcd = xQueueCreate(4, sizeof(LcdMsg));

  // Create timers
  tStepTimer = xTimerCreate("StepT", pdMS_TO_TICKS(1), pdTRUE, nullptr, stepTimer);      // periodic
  tCooldown  = xTimerCreate("Cool", pdMS_TO_TICKS(COOLDOWN_MS), pdFALSE, nullptr, cooldown); // one-shot

  // Create tasks
  xTaskCreatePinnedToCore(ButtonsTask, "ButtonsTask", 2048, nullptr, 4, &hBtnTask, 0); // 128 Hz, highest prio
  xTaskCreatePinnedToCore(MotorTask, "MotorTask", 4096, nullptr, 3, &hMotorTask, 1);
  xTaskCreatePinnedToCore(CatDetectTask, "CatDetectTask", 4096, nullptr, 2, &hDetectTask,0); // 64 Hz
  xTaskCreatePinnedToCore(ControllerTask, "ControllerTask", 4096, nullptr, 2, &hCtrlTask, 0);
  xTaskCreatePinnedToCore(LcdTask, "LcdTask", 3072, nullptr, 1, &hLcdTask, 0); // 50 Hz
  xTaskCreatePinnedToCore(MotorCmdTask, "MotorCmdTask", 3072, nullptr, 2, &hMCmdTask, 1);

  // LED setup
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // Button setup
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  // Step motor setup
  pinMode(PIN_STP_IN1, OUTPUT);
  pinMode(PIN_STP_IN2, OUTPUT);
  pinMode(PIN_STP_IN3, OUTPUT);
  pinMode(PIN_STP_IN4, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);

  // Ultrasonic sensor setup
  pinMode(PIN_US_TRIG, OUTPUT);
  pinMode(PIN_US_ECHO, INPUT);
  digitalWrite(PIN_US_TRIG, LOW);

}

void loop() {
  // Empty
}