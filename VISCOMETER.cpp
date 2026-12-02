#include "VISCOMETER.h"
#include <cmath>
#include <limits>
#include "esp_timer.h"

const float Viscometer::_gains[32] = {
    58.26087f, 50.43478f, 47.39130f, 43.91304f,
    41.21739f, 38.56522f, 36.13043f, 34.00000f,
    32.17391f, 30.91304f, 29.34783f, 28.26087f,
    26.86957f, 25.95652f, 25.17391f, 24.26087f,
    23.21739f, 22.60870f, 21.69565f, 20.86957f,
    20.08696f, 19.69565f, 19.08696f, 18.39130f,
    17.86957f, 17.52174f, 16.95652f, 16.52174f,
    16.08696f, 15.60870f, 15.21739f, 15.08696f
};

Viscometer::Viscometer(SimpleADC &first, SimpleADC &second,
                      DAC &dac, digital_pot &pot)
    : _first(first), _second(second), _dac(dac), _pot(pot),
      _verifiedSoapOutput(std::numeric_limits<float>::quiet_NaN())
{
}

bool Viscometer::isBusy() const
{
    return _state != State::UNINITIALIZED && _state != State::READY &&
           _state != State::CALIBRATED && _state != State::ERROR;
}

bool Viscometer::fail(Error error)
{
    _error = error;
    _state = State::ERROR;
    _hasAir = _hasSoap = _gainReady = _calibrated = false;
    _secondFilter = MovingAverage{};
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _dac.setVoltage(0.0f);
    _dacVoltage = 0.0f;
    // El main debe apagar el motor al detectar hasError().
    return false;
}

bool Viscometer::canStart()
{
    if (hasError() || isBusy()) return false;
    if (_state == State::UNINITIALIZED) return fail(Error::NOT_READY);
    return true;
}

bool Viscometer::begin()
{
    // No interrumpir un movimiento u operacion que sigue en curso.
    if (isBusy() || _pot.isBusy()) return false;
    _error = Error::NONE;
    _hasAir = _hasSoap = _gainReady = _calibrated = false;
    _firstFilter = MovingAverage{};
    _secondFilter = MovingAverage{};
    _air = _soap = _minimum = _soapAdjustedVoltage = 0.0f;
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _dacVoltage = 0.0f;
    _dac.setVoltage(0.0f);
    _selectedPosition = INITIAL_POSITION;
    if (!_pot.home()) return fail(Error::POT_REJECTED);
    _stateStart = esp_timer_get_time();
    _state = State::HOMING;
    return true;
}

bool Viscometer::startMove(int position, State waitingState)
{
    if (!_pot.set_Position(position)) return fail(Error::POT_REJECTED);
    _stateStart = esp_timer_get_time();
    _state = waitingState;
    return true;
}

bool Viscometer::movementFinished(int position)
{
    if (esp_timer_get_time() - _stateStart >= POT_TIMEOUT_US)
        return fail(Error::POT_TIMEOUT);
    if (_pot.isBusy()) return false;
    if (_pot.get_Position() != position) return fail(Error::POT_POSITION);
    return true;
}

bool Viscometer::sample(SimpleADC &adc, MovingAverage &filter,
                        int64_t now, bool firstStage)
{
    if (filter.count > 0 && now - filter.lastSample < SAMPLE_INTERVAL_US)
        return false;

    const float voltage = adc.read(ADC_READ_MV) / 1000.0f;
    const bool invalid = !std::isfinite(voltage) ||
        (firstStage ? (voltage <= 0.0f || voltage >= OP1_LIMIT_V)
                    : (voltage < 0.0f || voltage > OP2_MAX_V));
    if (invalid) return fail(firstStage ? Error::OP1_RANGE : Error::OP2_RANGE);

    // Una sola muestra por llamada; nunca rellenar con lecturas en rafaga.
    filter.lastSample = esp_timer_get_time();
    filter.sum -= filter.readings[filter.index];
    filter.readings[filter.index] = voltage;
    filter.sum += voltage;
    filter.index = (filter.index + 1) % SAMPLES;
    if (filter.count < SAMPLES) ++filter.count;
    return filter.count == SAMPLES;
}

bool Viscometer::measureAir()
{
    if (!canStart()) return false;
    _hasAir = _hasSoap = _gainReady = _calibrated = false;
    _air = _soap = _minimum = _soapAdjustedVoltage = 0.0f;
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _firstFilter = MovingAverage{};
    _secondFilter = MovingAverage{};
    _state = State::READ_AIR;
    return true;
}

bool Viscometer::measureSoap()
{
    if (!canStart()) return false;
    if (!_hasAir) return fail(Error::MISSING_AIR);
    _hasSoap = _gainReady = _calibrated = false;
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _firstFilter = MovingAverage{};
    _secondFilter = MovingAverage{};
    _state = State::READ_SOAP;
    return true;
}

bool Viscometer::adjustGain()
{
    if (!canStart()) return false;
    if (!_hasAir) return fail(Error::MISSING_AIR);
    if (!_hasSoap) return fail(Error::MISSING_SOAP);
    _gainReady = _calibrated = false;
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _minimum = _air + MIXTURE_FRACTION * (_soap - _air);
    const float difference = _soap - _minimum;
    if (!std::isfinite(difference) || difference <= 0.0f)
        return fail(Error::INVALID_SPAN);

    const float requiredGain = TARGET_VOLTAGE / (SECOND_GAIN * difference);
    if (!std::isfinite(requiredGain) ||
        requiredGain < _gains[31] || requiredGain > _gains[0])
        return fail(Error::GAIN_RANGE);

    // Mayor ganancia disponible que NO supera la requerida.
    for (int position = 0; position < 32; ++position) {
        if (_gains[position] <= requiredGain) {
            const float predictedOP1 = _soap * _gains[position];
            if (!std::isfinite(predictedOP1) ||
                predictedOP1 <= 0.0f || predictedOP1 >= OP1_LIMIT_V)
                return fail(Error::PREDICTED_OP1_RANGE);
            _selectedPosition = position;
            _firstFilter = MovingAverage{};
            _secondFilter = MovingAverage{};
            return startMove(position, State::WAIT_GAIN);
        }
    }
    return fail(Error::GAIN_RANGE);
}

bool Viscometer::adjustOffset()
{
    if (!canStart()) return false;
    if (!_gainReady) return fail(Error::NOT_READY);
    _calibrated = false;
    _verifiedSoapOutput = std::numeric_limits<float>::quiet_NaN();
    _firstFilter = MovingAverage{};
    _secondFilter = MovingAverage{};
    _stateStart = esp_timer_get_time();
    _state = State::SETTLE_OFFSET;
    return true;
}

void Viscometer::update()
{
    if (_state == State::UNINITIALIZED || hasError()) return;
    _pot.update();
    const int64_t now = esp_timer_get_time();

    switch (_state) {
    case State::HOMING:
        if (movementFinished(0))
            startMove(INITIAL_POSITION, State::INITIAL_POSITION);
        break;

    case State::INITIAL_POSITION:
        if (movementFinished(INITIAL_POSITION)) {
            _gain = _gains[INITIAL_POSITION];
            _state = State::READY;
        }
        break;

    case State::READ_AIR:
        if (sample(_first, _firstFilter, now, true)) {
            _air = _firstFilter.average() / _gain;
            _hasAir = true;
            _state = State::READY;
        }
        break;

    case State::READ_SOAP:
        if (sample(_first, _firstFilter, now, true)) {
            _soap = _firstFilter.average() / _gain;
            if (!std::isfinite(_soap) || _soap <= _air) {
                fail(Error::INVALID_SPAN);
                break;
            }
            _hasSoap = true;
            _state = State::READY;
        }
        break;

    case State::WAIT_GAIN:
        if (movementFinished(_selectedPosition)) {
            _gain = _gains[_selectedPosition];
            _gainReady = true;
            _state = State::READY;
        }
        break;

    case State::SETTLE_OFFSET:
        if (now - _stateStart >= OFFSET_SETTLE_US) {
            _firstFilter = MovingAverage{};
            _state = State::READ_OFFSET;
        }
        break;

    case State::READ_OFFSET:
        if (sample(_first, _firstFilter, now, true)) {
            _soapAdjustedVoltage = _firstFilter.average();
            // Fijar el JABON en 3 V: Vout = SECOND_GAIN * (OP1 - DAC).
            const float voltage = _soapAdjustedVoltage -
                                  TARGET_VOLTAGE / SECOND_GAIN;
            if (!std::isfinite(voltage) || voltage < 0.0f || voltage > DAC_MAX_V) {
                fail(Error::DAC_RANGE);
                break;
            }
            _dac.setVoltage(voltage);
            _dacVoltage = voltage; // Solicitado, no medido fisicamente.
            _stateStart = esp_timer_get_time();
            _state = State::SETTLE_OUTPUT;
        }
        break;

    case State::SETTLE_OUTPUT:
        if (now - _stateStart >= OUTPUT_SETTLE_US) {
            _secondFilter = MovingAverage{};
            _state = State::VERIFY_OUTPUT;
        }
        break;

    case State::VERIFY_OUTPUT:
        if (sample(_second, _secondFilter, now, false)) {
            _verifiedSoapOutput = _secondFilter.average();
            _calibrated = true;
            _state = State::CALIBRATED;
        }
        break;

    case State::CALIBRATED:
        sample(_second, _secondFilter, now, false);
        break;

    default:
        break;
    }
}

bool Viscometer::isOutputReady() const
{
    return _calibrated && _secondFilter.count == SAMPLES && !hasError();
}

float Viscometer::readOutput() const
{
    return isOutputReady() ? _secondFilter.average()
                          : std::numeric_limits<float>::quiet_NaN();
}

void Viscometer::resetOutputAverage()
{
    // No permitir que un reset externo interrumpa la verificacion de jabon.
    if (_state == State::CALIBRATED) _secondFilter = MovingAverage{};
}

const char *Viscometer::getErrorMessage() const
{
    switch (_error) {
    case Error::NONE: return "Sin error";
    case Error::NOT_READY: return "Calibracion no preparada para esta operacion";
    case Error::MISSING_AIR: return "Falta medir aire";
    case Error::MISSING_SOAP: return "Falta medir jabon";
    case Error::OP1_RANGE: return "OP1 invalido: debe ser mayor que 0 y menor que 3 V";
    case Error::INVALID_SPAN: return "Rango invalido: jabon debe ser mayor que aire";
    case Error::GAIN_RANGE: return "Ganancia requerida fuera de la tabla";
    case Error::PREDICTED_OP1_RANGE: return "OP1 previsto fuera de rango con la nueva ganancia";
    case Error::POT_REJECTED: return "El potenciometro rechazo el movimiento";
    case Error::POT_TIMEOUT: return "El movimiento del potenciometro excedio 15 s";
    case Error::POT_POSITION: return "Posicion reportada del potenciometro incorrecta";
    case Error::DAC_RANGE: return "Voltaje solicitado al DAC fuera de 0 a 3.3 V";
    case Error::OP2_RANGE: return "OP2 invalido: lectura fuera de 0 a 3.3 V";
    }
    return "Error desconocido";
}


float Viscometer::viscosityFromWaterPercent(float percent)
{
    if (!std::isfinite(percent) || percent < 0.0f || percent > MAX_WATER_PERCENT)
        return std::numeric_limits<float>::quiet_NaN();
    // Horner. Se conserva la ecuacion EXACTA, incluida la subida 22..25 %.
    return (POLY_A * percent + POLY_B) * percent + POLY_C;
}

Viscometer::ViscosityRange Viscometer::classifyViscosity(float cp)
{
    if (!std::isfinite(cp) || cp < 0.0f) return ViscosityRange::INVALID;
    if (cp >= ND_THRESHOLD_CP) return ViscosityRange::ND;
    if (cp >= HIGH_THRESHOLD_CP) return ViscosityRange::HIGH;
    if (cp >= LOW_THRESHOLD_CP) return ViscosityRange::LOW;
    return ViscosityRange::WASTE;
}

float Viscometer::getEstimatedDilutedOutput() const
{
    if (!_calibrated || hasError())
        return std::numeric_limits<float>::quiet_NaN();

    // Referencia provisional de la mezcla con 25 % de agua.
    // Volver a comprobarla si cambia la placa o la calibracion.
    return 0.1420f;
}

Viscometer::ViscosityReading Viscometer::readViscosity() const
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    ViscosityReading result{readOutput(), nan, nan, ViscosityRange::INVALID,
                            ConversionStatus::NOT_READY};
    if (!isOutputReady()) return result;

    const float pure = _verifiedSoapOutput;
    const float diluted = getEstimatedDilutedOutput();
    const float span = pure - diluted;
    if (!std::isfinite(pure) || !std::isfinite(diluted) ||
        !std::isfinite(span) || span <= 0.0f || diluted < 0.0f ||
        pure > OP2_MAX_V || !std::isfinite(result.voltage)) {
        result.status = ConversionStatus::INVALID_CALIBRATION;
        return result;
    }

    // Aproximacion autorizada: porcentaje lineal entre ambos extremos.
    float percent = MAX_WATER_PERCENT * (pure - result.voltage) / span;
    result.status = ConversionStatus::OK;
    if (percent < 0.0f) {
        percent = 0.0f;
        result.status = ConversionStatus::CLAMPED_PURE;
    } else if (percent > MAX_WATER_PERCENT) {
        percent = MAX_WATER_PERCENT;
        result.status = ConversionStatus::CLAMPED_DILUTED;
    }
    // No extrapolar. En los extremos se reporta explicitamente LIMITADO.
    result.waterPercent = percent;
    result.cp = viscosityFromWaterPercent(percent);
    result.range = classifyViscosity(result.cp);
    return result;
}

const char *Viscometer::rangeName(ViscosityRange range)
{
    switch (range) {
    case ViscosityRange::ND: return "ND";
    case ViscosityRange::HIGH: return "HIGH";
    case ViscosityRange::LOW: return "LOW";
    case ViscosityRange::WASTE: return "WASTE";
    case ViscosityRange::INVALID: return "SIN_DATO";
    }
    return "SIN_DATO";
}

const char *Viscometer::conversionStatusName(ConversionStatus status)
{
    switch (status) {
    case ConversionStatus::OK: return "ESTIMADO";
    case ConversionStatus::CLAMPED_PURE: return "LIMITADO_A_0_PCT";
    case ConversionStatus::CLAMPED_DILUTED: return "LIMITADO_A_25_PCT";
    case ConversionStatus::NOT_READY: return "SIN_PROMEDIO_VALIDO";
    case ConversionStatus::INVALID_CALIBRATION: return "EXTREMOS_NO_VALIDOS";
    }
    return "SIN_DATO";
}
