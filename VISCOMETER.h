#ifndef VISCOMETER_H
#define VISCOMETER_H

#include <stdint.h>
#include "SimpleADC.h"
#include "DAC.h"
#include "digital_pot.h"

class Viscometer
{
public:
    enum class State {
        UNINITIALIZED, HOMING, INITIAL_POSITION, READY,
        READ_AIR, READ_SOAP, WAIT_GAIN,
        SETTLE_OFFSET, READ_OFFSET, SETTLE_OUTPUT, VERIFY_OUTPUT,
        CALIBRATED, ERROR
    };

    enum class Error {
        NONE, NOT_READY, MISSING_AIR, MISSING_SOAP,
        OP1_RANGE, INVALID_SPAN, GAIN_RANGE, PREDICTED_OP1_RANGE,
        POT_REJECTED, POT_TIMEOUT, POT_POSITION, DAC_RANGE, OP2_RANGE
    };

    Viscometer(SimpleADC &first, SimpleADC &second,
               DAC &dac, digital_pot &pot);

    // Inician operaciones. true = orden aceptada, NO operacion terminada.
    // Los objetos de hardware deben estar configurados antes de begin().
    bool begin();
    void update();
    bool measureAir();
    bool measureSoap();
    bool adjustGain();
    bool adjustOffset();

    State getState() const { return _state; }
    bool isBusy() const;
    bool isReady() const { return _state == State::READY; }
    bool hasError() const { return _state == State::ERROR; }
    Error getError() const { return _error; }
    const char *getErrorMessage() const;
    bool hasAirMeasurement() const { return _hasAir; }
    bool hasSoapMeasurement() const { return _hasSoap; }
    bool isCalibrated() const { return _calibrated; }
    bool isGainAdjusted() const { return _gainReady; }

    // Getter sin esperas. update() mantiene el promedio movil de OP2.
    // Devuelve NaN mientras no haya 100 muestras validas.
    float readOutput() const;
    bool isOutputReady() const;
    // Usar al introducir otra muestra, para descartar el historial anterior.
    void resetOutputAverage();

    // Modelo provisional: OP2 -> porcentaje estimado de agua -> cP.
    // ND incluye el equivalente a 0..1 % de agua. No prueba pureza quimica.
    enum class ViscosityRange { ND, HIGH, LOW, WASTE, INVALID };
    enum class ConversionStatus {
        OK, CLAMPED_PURE, CLAMPED_DILUTED, NOT_READY, INVALID_CALIBRATION
    };

    struct ViscosityReading {
        float voltage;
        float waterPercent;
        float cp;
        ViscosityRange range;
        ConversionStatus status;
        bool isValid() const { return range != ViscosityRange::INVALID; }
        bool isClamped() const {
            return status == ConversionStatus::CLAMPED_PURE ||
                   status == ConversionStatus::CLAMPED_DILUTED;
        }
    };

    // Una sola instantanea: voltaje, porcentaje, cP y etiqueta coherentes.
    // Sin lecturas ADC extra, esperas ni cambios de calibracion.
    ViscosityReading readViscosity() const;
    float readViscosityCP() const { return readViscosity().cp; }
    float getEstimatedDilutedOutput() const;
    static float viscosityFromWaterPercent(float percent);
    static ViscosityRange classifyViscosity(float cp);
    static const char *rangeName(ViscosityRange range);
    static const char *conversionStatusName(ConversionStatus status);
    static float getNDThresholdCP() { return ND_THRESHOLD_CP; }
    static float getHighThresholdCP() { return HIGH_THRESHOLD_CP; }
    static float getLowThresholdCP() { return LOW_THRESHOLD_CP; }
    static float getModelMinimumCP() { return MODEL_MIN_CP; }
    static float getBandWidthCP() { return BAND_WIDTH_CP; }

    int getStep() { return _pot.get_Position(); }
    float getAirVoltage() const { return _air; }
    float getSoapVoltage() const { return _soap; }
    float getMinimumVoltage() const { return _minimum; }
    float getGain() const { return _gain; }
    float getSecondGain() const { return SECOND_GAIN; }
    float getTargetVoltage() const { return TARGET_VOLTAGE; }
    float getDACVoltage() const { return _dacVoltage; }
    float getSoapAdjustedVoltage() const { return _soapAdjustedVoltage; }
    float getFirstAverage() const { return _firstFilter.average(); }
    // El nuevo offset fija el jabon al objetivo, no al span de la tabla.
    float getExpectedSoapOutput() const { return TARGET_VOLTAGE; }
    float getExpectedMinimumOutput() const {
        return TARGET_VOLTAGE - SECOND_GAIN * _gain * (_soap - _minimum);
    }
    // Promedio real de OP2 tomado en jabon, despues de aplicar el DAC.
    // Es diagnostico: no se utiliza para corregir automaticamente el DAC.
    float getVerifiedSoapOutput() const { return _verifiedSoapOutput; }
    float getSoapOutputError() const {
        return _verifiedSoapOutput - TARGET_VOLTAGE;
    }

private:
    static constexpr int SAMPLES = 100;
    static constexpr int INITIAL_POSITION = 20;
    static constexpr int64_t SAMPLE_INTERVAL_US = 10000LL;
    static constexpr int64_t POT_TIMEOUT_US = 15000000LL;
    static constexpr int64_t OFFSET_SETTLE_US = 2500000LL;
    static constexpr int64_t OUTPUT_SETTLE_US = 2000000LL;
    static constexpr float SECOND_GAIN = 12.0f;
    static constexpr float TARGET_VOLTAGE = 3.0f;
    static constexpr float MIXTURE_FRACTION = 0.13043478f;
    static constexpr float OP1_LIMIT_V = 3.0f;
    static constexpr float DAC_MAX_V = 3.3f;
    static constexpr float OP2_MAX_V = 3.3f;

    // x es porcentaje de agua expresado de 0 a 25, NO fraccion 0..0.25.
    // Ecuacion del usuario: cP = 2.1133*x^2 - 93.18*x + 1270.
    static constexpr float POLY_A = 2.1133f;
    static constexpr float POLY_B = -93.18f;
    static constexpr float POLY_C = 1270.0f;
    static constexpr float MAX_WATER_PERCENT = 25.0f;
    static constexpr float ND_MAX_WATER_PERCENT = 1.0f;
    // La curva alcanza su minimo en 22.0461 %, no en 25 %.
    static constexpr float VERTEX_PERCENT = -POLY_B / (2.0f * POLY_A);
    static constexpr float MODEL_MIN_CP =
        (POLY_A * VERTEX_PERCENT + POLY_B) * VERTEX_PERCENT + POLY_C;
    static constexpr float ND_THRESHOLD_CP =
        (POLY_A * ND_MAX_WATER_PERCENT + POLY_B) * ND_MAX_WATER_PERCENT + POLY_C;
    static constexpr float BAND_WIDTH_CP = (ND_THRESHOLD_CP - MODEL_MIN_CP) / 3.0f;
    static constexpr float HIGH_THRESHOLD_CP = ND_THRESHOLD_CP - BAND_WIDTH_CP;
    static constexpr float LOW_THRESHOLD_CP = ND_THRESHOLD_CP - 2.0f * BAND_WIDTH_CP;

    struct MovingAverage {
        float readings[SAMPLES] = {};
        float sum = 0.0f;
        int index = 0;
        int count = 0;
        int64_t lastSample = 0;
        float average() const { return count > 0 ? sum / count : 0.0f; }
    };

    bool canStart();
    bool fail(Error error);
    bool startMove(int position, State waitingState);
    bool movementFinished(int position);
    bool sample(SimpleADC &adc, MovingAverage &filter,
                int64_t now, bool firstStage);

    SimpleADC &_first;
    SimpleADC &_second;
    DAC &_dac;
    digital_pot &_pot;
    static const float _gains[32];

    State _state = State::UNINITIALIZED;
    Error _error = Error::NONE;
    int64_t _stateStart = 0;
    int _selectedPosition = INITIAL_POSITION;
    float _air = 0.0f;
    float _soap = 0.0f;
    float _gain = _gains[INITIAL_POSITION];
    float _minimum = 0.0f;
    float _dacVoltage = 0.0f;
    float _soapAdjustedVoltage = 0.0f;
    float _verifiedSoapOutput;
    bool _hasAir = false;
    bool _hasSoap = false;
    bool _gainReady = false;
    bool _calibrated = false;
    MovingAverage _firstFilter;
    MovingAverage _secondFilter;
};

#endif
