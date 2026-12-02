#ifndef VISCOMETER_DEFINITIONS_H
#define VISCOMETER_DEFINITIONS_H

#include <stdint.h>
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "H_bridge.h"
#include "QuadratureEncoder.h"
#include "SimpleGPIO.h"
#include "SimpleADC.h"
#include "DAC.h"
#include "digital_pot.h"
#include "VISCOMETER.h"
#include <cstdio>
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Pines originales del proyecto.
#define DAC_PIN GPIO_NUM_25
#define CS_PIN GPIO_NUM_26
#define UD_PIN GPIO_NUM_14
#define INC_PIN GPIO_NUM_27
#define OP_ONE GPIO_NUM_35
#define OP_TWO GPIO_NUM_34
#define INI_BUTTON GPIO_NUM_0

static constexpr float MOTOR_THRESHOLD = 56.0f;
static constexpr float MOTOR_DUTY = -20.0f;
static constexpr float ENCODER_PPR = 495.45f;
static constexpr float DEGREES_PER_EDGE = 360.0f / (2.0f * ENCODER_PPR);

static constexpr int64_t AIR_DURATION = 60000000LL;
static constexpr int64_t SOAP_DURATION = 60000000LL;
static constexpr int64_t SAMPLE_DURATION = 60000000LL;
static constexpr int64_t PRINT_INTERVAL = 500000LL;
static constexpr int64_t NOTICE_INTERVAL = 10000000LL;
static constexpr int64_t BUTTON_DEBOUNCE_US = 50000LL;
static constexpr int64_t RPM_UPDATE_US = 100000LL;
static constexpr int64_t POLL_PERIOD_US = 1000LL;

enum class ProcessState {
    INITIALIZING, WAIT_START, STABILIZE_AIR, READ_AIR,
    WAIT_SOAP, STABILIZE_SOAP, READ_SOAP, ADJUST_GAIN, ADJUST_OFFSET,
    WAIT_SAMPLE, STABILIZE_SAMPLE, READ_SAMPLE, ERROR
};

#endif
