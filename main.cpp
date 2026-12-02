#include "definitions.h"

// Objetos definidos una sola vez, fuera del header.
static H_bridge motor;
static QuadratureEncoder encoder;
static DAC salida;
static SimpleADC first;
static SimpleADC second;
static SimpleGPIO button;
static digital_pot pot(CS_PIN, UD_PIN, INC_PIN);
static Viscometer visco(first, second, salida, pot);

// ESP_TIMER_TASK: callback en contexto de tarea; NO es una ISR.
static void pollingTimerCallback(void *arg)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(arg));
}

struct DebouncedButton {
    int last;
    int stable;
    int64_t changedAt;

    bool pressed(int reading, int64_t now)
    {
        if (reading != last) {
            last = reading;
            changedAt = now;
        }
        if (now - changedAt >= BUTTON_DEBOUNCE_US && reading != stable) {
            stable = reading;
            return stable == 0;
        }
        return false;
    }
};

extern "C" void app_main()
{
    uint8_t motorPins[] = {32, 33};
    uint8_t pwmChannels[] = {0, 1};
    uint8_t encoderPins[] = {19, 18};

    motor.setup(motorPins, pwmChannels, LEDC_TIMER_0, MOTOR_THRESHOLD);
    motor.setDuty(0);
    pot.setup();
    button.setup(INI_BUTTON, GPIO_MODE_INPUT, GPIO_PULLUP_ONLY);
    salida.setup(DAC_PIN);
    salida.setVoltage(0.0f);

    if (!first.setup(OP_ONE, ADC_BITWIDTH_12) ||
        !second.setup(OP_TWO, ADC_BITWIDTH_12)) {
        printf("ERROR: no se pudieron configurar los ADC. Motor apagado.\n");
        return;
    }
    encoder.setup(encoderPins, DEGREES_PER_EDGE);

    esp_timer_handle_t pollingTimer = nullptr;
    esp_timer_create_args_t config = {};
    config.callback = pollingTimerCallback;
    config.arg = xTaskGetCurrentTaskHandle();
    config.dispatch_method = ESP_TIMER_TASK;
    config.name = "visco_poll";
    config.skip_unhandled_events = true;
    esp_err_t err = esp_timer_create(&config, &pollingTimer);
    if (err == ESP_OK)
        err = esp_timer_start_periodic(pollingTimer, POLL_PERIOD_US);
    if (err != ESP_OK) {
        printf("ERROR: temporizador: %s. Motor apagado.\n", esp_err_to_name(err));
        if (pollingTimer != nullptr) esp_timer_delete(pollingTimer);
        return;
    }

    if (!visco.begin()) {
        printf("ERROR: no se pudo iniciar: %s\n", visco.getErrorMessage());
        esp_timer_stop(pollingTimer);
        esp_timer_delete(pollingTimer);
        return;
    }

    ProcessState state = ProcessState::INITIALIZING;
    int64_t stateStart = esp_timer_get_time();
    int64_t lastPrint = stateStart;
    int64_t lastNotice = stateStart;
    int64_t lastRpm = stateStart;
    float rpm = 0.0f;
    const int initialButton = button.get();
    DebouncedButton debounce{initialButton, initialButton, stateStart};

    printf("\nCALIBRACION: 100 muestras / 10 ms; objetivo OP2 = 3.0 V.\n");
    printf("OP1 -> GPIO35; OP2 -> GPIO34; DAC -> GPIO25; boton BOOT -> GPIO0.\n");
    printf("cP ESTIMADOS: porcentaje de agua aproximado desde OP2.\n");
    printf("Modelo: 2.1133*x*x - 93.18*x + 1270; x de 0 a 25 por ciento.\n");
    printf("Rangos cP: ND >= %.2f | HIGH >= %.2f | LOW >= %.2f | WASTE inferior.\n",
           Viscometer::getNDThresholdCP(), Viscometer::getHighThresholdCP(),
           Viscometer::getLowThresholdCP());
    printf("Inicializando potenciometro...\n");

    // Estas transiciones se ejecutan una sola vez por evento.
    auto stopWithError = [&](const char *message) {
        motor.setDuty(0);
        salida.setVoltage(0.0f);
        state = ProcessState::ERROR;
        printf("ERROR: %s\nMotor apagado y DAC en cero. Reinicia para reintentar.\n",
               message);
    };

    while (true) {
        // El resto de las esperas se resuelve por polling del tiempo.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (state == ProcessState::ERROR) continue;

        visco.update();
        const int64_t now = esp_timer_get_time();
        const bool press = debounce.pressed(button.get(), now);

        if (visco.hasError()) {
            stopWithError(visco.getErrorMessage());
            continue;
        }

        if (now - lastRpm >= RPM_UPDATE_US) {
            rpm = encoder.getSpeed() / 6.0f;
            lastRpm = now;
        }

        switch (state) {
        case ProcessState::INITIALIZING:
            if (visco.isReady()) {
                state = ProcessState::WAIT_START;
                printf("Pot listo: posicion %d | Ganancia %.5f\n",
                       visco.getStep(), visco.getGain());
                printf("Coloca la sonda en AIRE y presiona para encender el motor.\n");
            }
            break;

        case ProcessState::WAIT_START:
            if (press) {
                motor.setDuty(MOTOR_DUTY);
                stateStart = lastNotice = now;
                state = ProcessState::STABILIZE_AIR;
                printf("Motor encendido (duty %.1f). Estabilizando aire durante 60 s.\n",
                       MOTOR_DUTY);
            }
            break;

        case ProcessState::STABILIZE_AIR:
            if (now - stateStart >= AIR_DURATION) {
                if (!visco.measureAir()) {
                    stopWithError("No se pudo iniciar la medicion de aire");
                    break;
                }
                state = ProcessState::READ_AIR;
                printf("AIRE: tomando 100 muestras de OP1.\n");
            }
            break;

        case ProcessState::READ_AIR:
            if (visco.hasAirMeasurement() && !visco.isBusy()) {
                motor.setDuty(0);
                printf("AIRE | OP1: %.4f V | Entrada estimada: %.3f mV\n",
                       visco.getFirstAverage(), visco.getAirVoltage() * 1000.0f);
                printf("Motor apagado. Espera a que se detenga.\n");
                printf("Coloca la sonda en JABON PURO y presiona.\n");
                state = ProcessState::WAIT_SOAP;
            }
            break;

        case ProcessState::WAIT_SOAP:
            if (press) {
                motor.setDuty(MOTOR_DUTY);
                stateStart = lastNotice = now;
                state = ProcessState::STABILIZE_SOAP;
                printf("Motor encendido. Estabilizando jabon durante 60 s.\n");
            }
            break;

        case ProcessState::STABILIZE_SOAP:
            if (now - stateStart >= SOAP_DURATION) {
                if (!visco.measureSoap()) {
                    stopWithError("No se pudo iniciar la medicion de jabon");
                    break;
                }
                state = ProcessState::READ_SOAP;
                printf("JABON: tomando 100 muestras de OP1.\n");
            }
            break;

        case ProcessState::READ_SOAP:
            if (visco.hasSoapMeasurement() && !visco.isBusy()) {
                printf("JABON | OP1: %.4f V | Entrada estimada: %.3f mV\n",
                       visco.getFirstAverage(), visco.getSoapVoltage() * 1000.0f);
                if (!visco.adjustGain()) {
                    stopWithError(visco.getErrorMessage());
                    break;
                }
                state = ProcessState::ADJUST_GAIN;
                printf("Ajustando ganancia. Manten la sonda en jabon puro.\n");
            }
            break;

        case ProcessState::ADJUST_GAIN:
            if (visco.isGainAdjusted() && !visco.isBusy()) {
                printf("Pot: %d | Ganancia OP1: %.5f | Ganancia total: %.5f\n",
                       visco.getStep(), visco.getGain(),
                       visco.getGain() * visco.getSecondGain());
                if (!visco.adjustOffset()) {
                    stopWithError(visco.getErrorMessage());
                    break;
                }
                state = ProcessState::ADJUST_OFFSET;
                printf("Estabilizando OP1, calculando DAC y verificando OP2.\n");
                printf("Manten el JABON PURO hasta terminar.\n");
            }
            break;

        case ProcessState::ADJUST_OFFSET:
            if (visco.isCalibrated()) {
                printf("\nCALIBRACION TERMINADA\n");
                printf("OP1 jabon tras ajuste: %.4f V | DAC solicitado: %.4f V\n",
                       visco.getSoapAdjustedVoltage(), visco.getDACVoltage());
                printf("OP2 objetivo: %.3f V | Medido: %.4f V | Diferencia: %+.4f V\n",
                       visco.getExpectedSoapOutput(), visco.getVerifiedSoapOutput(),
                       visco.getSoapOutputError());
                printf("Salida estimada de referencia diluida: %.4f V\n",
                       visco.getExpectedMinimumOutput());
                printf("Modelo cP: OP2 jabon verificado (0%%): %.4f V | OP2 estimado (25%%): %.4f V\n",
                       visco.getVerifiedSoapOutput(), visco.getEstimatedDilutedOutput());
                printf("La verificacion es diagnostica; no corrige el DAC automaticamente.\n");
                motor.setDuty(0);
                printf("Motor apagado. Espera a que se detenga.\n");
                printf("Coloca la MUESTRA y presiona para medir.\n");
                state = ProcessState::WAIT_SAMPLE;
            }
            break;

        case ProcessState::WAIT_SAMPLE:
            if (press) {
                visco.resetOutputAverage();
                motor.setDuty(MOTOR_DUTY);
                stateStart = lastNotice = now;
                state = ProcessState::STABILIZE_SAMPLE;
                printf("Motor encendido. Mezclando/estabilizando muestra durante 60 s.\n");
            }
            break;

        case ProcessState::STABILIZE_SAMPLE:
            if (now - stateStart >= SAMPLE_DURATION) {
                // Promediar solo muestras posteriores a la estabilizacion.
                visco.resetOutputAverage();
                lastPrint = now;
                state = ProcessState::READ_SAMPLE;
                printf("Tomando 100 muestras nuevas de OP2...\n");
                printf("Presiona para detener el motor y cambiar de muestra.\n");
            }
            break;

        case ProcessState::READ_SAMPLE:
            if (press) {
                motor.setDuty(0);
                state = ProcessState::WAIT_SAMPLE;
                printf("Motor apagado. Espera a que se detenga y cambia la muestra.\n");
                printf("Presiona para iniciar otra medicion.\n");
            } else if (visco.isOutputReady() && now - lastPrint >= PRINT_INTERVAL) {
                lastPrint = now;
                const Viscometer::ViscosityReading reading = visco.readViscosity();
                if (reading.isValid()) {
                    printf("OP2 promedio: %.4f V | RPM: %.1f | cP: %.2f | %s",
                           reading.voltage, rpm, reading.cp,
                           Viscometer::rangeName(reading.range));
                    if (reading.isClamped())
                        printf(" | %s", Viscometer::conversionStatusName(reading.status));
                    printf("\n");
                } else {
                    printf("OP2 promedio: %.4f V | RPM: %.1f | cP: -- | SIN_DATO (%s)\n",
                           reading.voltage, rpm,
                           Viscometer::conversionStatusName(reading.status));
                }
            }
            break;

        case ProcessState::ERROR:
            break;
        }

        if ((state == ProcessState::STABILIZE_AIR ||
             state == ProcessState::STABILIZE_SOAP ||
             state == ProcessState::STABILIZE_SAMPLE) &&
            now - lastNotice >= NOTICE_INTERVAL) {
            lastNotice = now;
            printf("Estabilizando: %.0f s | RPM: %.1f\n",
                   (now - stateStart) / 1000000.0, rpm);
        }
    }
}
