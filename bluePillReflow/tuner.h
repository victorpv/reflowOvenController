#ifndef TUNER_H
#define TUNER_H

/*
 * Oven model and autotune
 * ----------------------------------------------------------------------------
 * A reflow profile asks for a temperature against time.  Following it with a
 * plain PID is hard for a toaster oven, for two reasons:
 *
 *   - the plant has a long lag, so any error the integrator accumulates during a
 *     ramp is only paid back afterwards, as overshoot;
 *   - the duty needed to hold a temperature changes with temperature, and the
 *     duty needed to *ramp* at a given rate is a different number again.  A PID
 *     has to re-learn both every time the profile changes direction.
 *
 * So the oven is measured once, and the result is used as a feed-forward that
 * the PID only has to trim.  The measurement is a relay experiment at two
 * temperatures, followed by one timed cooling window.  From that:
 *
 *   - ku / pu:  ultimate gain and period, from the amplitude and period of the
 *               relay oscillation.  Gains are derived from these (Tyreus-Luyben,
 *               which trades speed for not overshooting - the right trade for a
 *               heater that cannot cool);
 *   - dutyAtRef / dutyPerDeg: the steady-state duty curve.  The mean duty of the
 *               relay run *is* the duty that holds that temperature;
 *   - dutyPerRate: how much extra duty buys 1 degC/s of ramp.  Steady state is
 *               duty = B*(T-ambient)/a and the duty curve slope is B/a, so with
 *               B measured from the cooling rate, a is known.  This has to be
 *               measured over a long window: the slope of a single relay half
 *               cycle reads about a third of the truth, because the thermocouple
 *               plus the rolling average lag it by ten seconds or so.
 *
 * With no model stored (fresh board, factory reset) the feed-forward terms are
 * zero and the controller behaves as it did before.
 *
 * The run is long by nature - a few relay cycles at two temperatures plus the
 * cooling window - because that is what it takes to see a slow oven's period.
 * It is interruptible: a click puts the state machine back into CoolDown and
 * drives the element off.
 *
 * Everything here switches on the same rolling average temperature the PID sees,
 * not on a raw thermocouple reading, so the numbers describe the loop as the
 * firmware actually runs it.
 */

#define OVEN_MODEL_MAGIC 0x4F

typedef struct ovenModel_t {
    uint8_t magic;       // OVEN_MODEL_MAGIC once the model has been measured
    float   refTemp;     // degC, working point the duty curve is anchored on
    float   dutyAtRef;   // % duty that holds refTemp with the fan at its usual speed
    float   dutyPerDeg;  // % per degC, slope of the steady state duty curve
    float   dutyPerRate; // % duty that buys 1 degC/s of ramp
    float   ku;          // ultimate gain, % per degC (the lower of the two points)
    float   pu;          // ultimate period, s
    uint8_t crc;
} ovenModel_t;

ovenModel_t ovenModel;

// ----------------------------------------------------------------------------
// the model, as used by the control loop

bool modelValid(void) {
    return ovenModel.magic == OVEN_MODEL_MAGIC
        && ovenModel.crc == crc8((uint8_t *)&ovenModel, sizeof(ovenModel_t) - sizeof(uint8_t));
}

float percentClamp(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 100.0f) return 100.0f;
    return v;
}

/*
 * Steady state duty hint for a temperature.  Outside the measured range this is
 * an extrapolation, which is why it is clamped: the oven cannot use more than
 * 100 % and never needs less than 0 %.
 */
float dutyForTemp(float temp) {
    if (!modelValid()) return 0.0f;
    return percentClamp(ovenModel.dutyAtRef + ovenModel.dutyPerDeg * (temp - ovenModel.refTemp));
}

/*
 * Feed-forward for the lead limited setpoint: the duty that holds it plus the
 * duty that moves the oven at `rate` degC/s.  Added to the PID output, so the
 * integral term only has to cover what the model gets wrong.
 */
float feedForwardDuty(float setpoint, float rate) {
    if (!modelValid()) return 0.0f;
    return percentClamp(dutyForTemp(setpoint) + ovenModel.dutyPerRate * rate);
}

/*
 * Fastest ramp this oven can hold at `temp`, degC/s: whatever duty is left over
 * once the steady state requirement is covered.  Used to tell the user whether
 * the ramp rate in their profile is reachable at all.
 */
float maxFeasibleRate(float temp) {
    if (!modelValid() || ovenModel.dutyPerRate <= 0.0f) return 0.0f;
    return (100.0f - dutyForTemp(temp)) / ovenModel.dutyPerRate;
}

// ----------------------------------------------------------------------------
// persistence
//
// The model is small and read once at boot, so it goes next to the PID values
// with its own magic and CRC: a blank or half-written EEPROM reads back as "no
// model", not as a plausible-looking wrong one.

const uint16_t offsetOvenModel = maxProfiles * sizeof(profile_t) + 3 + sizeof(PID_t);

void saveOvenModel(void) {
    ovenModel.crc = crc8((uint8_t *)&ovenModel, sizeof(ovenModel_t) - sizeof(uint8_t));
    do {} while (!(eeprom_is_ready()));
    eeprom_write_block(&ovenModel, offsetOvenModel, sizeof(ovenModel_t));
}

void loadOvenModel(void) {
    do {} while (!(eeprom_is_ready()));
    eeprom_read_block(&ovenModel, offsetOvenModel, sizeof(ovenModel_t));
    if (!modelValid()) {
        ovenModel.magic = 0;      // no model, no feed-forward
        ovenModel.crc   = 0;
    }
}

/*
 * Wipe the model, in RAM and in EEPROM.  Factory reset has to leave the
 * controller exactly as it shipped, and a stored model is not part of that: it
 * describes one particular oven, so keeping it would keep the feed-forward.
 */
void clearOvenModel(void) {
    ovenModel = ovenModel_t();    // magic 0, crc 0, everything else zero
    do {} while (!(eeprom_is_ready()));
    eeprom_write_block(&ovenModel, offsetOvenModel, sizeof(ovenModel_t));
}

// ----------------------------------------------------------------------------
// read-only page
//
// The model the feed-forward runs on, so the numbers can be checked against what
// the oven actually does before anything is trusted to them.  Reached from
// PID Settings.  It draws over the menu and blocks until the knob is pressed
// again, so it feeds the watchdog while it waits - nothing else does.

void showOvenModelPage(void) {
    tft.fillScreen(WHITE);
    tft.setTextSize(1);
    tft.setTextColor(BLACK, WHITE);
    tft.setCursor(4, 2);
    tft.print("Oven model");

    if (!modelValid()) {
        tft.setTextSize(1);
        tft.setCursor(4, 40);
        tft.print("no model stored");
        tft.setCursor(4, 56);
        tft.print("run Autotune Oven");
        tft.setCursor(4, 68);
        tft.print("to measure this one");
    }
    else {
        uint8_t y = 20;

        tft.setCursor(4, y);  tft.print("ref temp");
        tft.setCursor(64, y); printFloat(ovenModel.refTemp, 1); tft.print("\367C");
        y += 12;

        tft.setCursor(4, y);  tft.print("duty@ref");
        tft.setCursor(64, y); printFloat(ovenModel.dutyAtRef, 1); tft.print("%");
        y += 12;

        tft.setCursor(4, y);  tft.print("duty/C");
        tft.setCursor(64, y); printFloat(ovenModel.dutyPerDeg, 2); tft.print("%");
        y += 12;

        tft.setCursor(4, y);  tft.print("duty/rate");
        tft.setCursor(64, y); printFloat(ovenModel.dutyPerRate, 1); tft.print("%/C/s");
        y += 12;

        tft.setCursor(4, y);  tft.print("Ku");
        tft.setCursor(64, y); printFloat(ovenModel.ku, 1); tft.print("%/C");
        y += 12;

        tft.setCursor(4, y);  tft.print("Pu");
        tft.setCursor(64, y); printFloat(ovenModel.pu, 0); tft.print("s");
        y += 12;

        // what this model says the oven can hold at the profile's peak
        tft.setCursor(4, y);  tft.print("max ramp");
        tft.setCursor(64, y); printFloat(maxFeasibleRate(activeProfile.peakTemp), 2); tft.print("C/s");
    }

    tft.setCursor(4, 140);
    tft.print("click to go back");

    // wait for the knob, keeping the watchdog fed: loop() is not running
    Encoder.getValue();                 // drop rotation from the click that opened this
    while (true) {
        WDT_FEED();
        ClickEncoder::Button b = Encoder.getButton();
        if (b == ClickEncoder::Clicked || b == ClickEncoder::DoubleClicked) break;
        Encoder.getValue();
        delay(5);
    }
}

// ----------------------------------------------------------------------------
// relay autotune

typedef enum {
    TuneOff = 0,
    TuneHeat,   // full power up to a working point
    TuneRelay,  // bang-bang around that working point
    TuneCool    // element off, measuring how fast the oven sheds heat
} tunePhase_t;

typedef struct tuneRun_t {
    tunePhase_t phase;
    uint8_t  point;          // 0 = lower working point, 1 = upper
    float    targets[2];
    float    target;
    bool     relayOn;
    uint32_t pointSince;
    uint32_t halfSince;
    float    halfTemp;
    float    lastOnDt, lastOffDt;
    float    cycMin, cycMax;
    uint8_t  cyclesSeen;
    uint8_t  samples;
    float    sumOnDt, sumOffDt, sumAmp;
    // cooling window
    uint32_t coolSince;
    float    coolStartTemp;
    float    coolSeconds;
    // per point results
    float    pu[2], amp[2], duty[2], ku[2];
} tuneRun_t;

tuneRun_t tuneRun;

bool ovenTuneActive(void) {
    return tuneRun.phase != TuneOff;
}

void ovenTuneCancel(void) {
    tuneRun.phase = TuneOff;
    tuneRun.relayOn = false;
}

/*
 * Where the two working points come from: the soak and just under the peak of
 * the active profile.  That is the range the controller actually works in, and
 * two points are enough for the straight line the feed-forward needs.
 */
void startOvenTune(void) {
    float t1 = activeProfile.soakTempB;
    float t2 = activeProfile.peakTemp - TUNE_PEAK_MARGIN;

    if (t2 < t1 + 30) {   // profile too narrow to separate the points
        t1 = (activeProfile.soakTempB + activeProfile.peakTemp) * 0.5f - 15.0f;
        t2 = t1 + 30.0f;
    }

    tuneRun.targets[0] = t1;
    tuneRun.targets[1] = t2;
    tuneRun.target     = t1;
    tuneRun.point      = 0;
    tuneRun.phase      = TuneHeat;
    tuneRun.relayOn    = true;
    tuneRun.pointSince = millis();
    tuneRun.halfSince  = millis();
    tuneRun.halfTemp   = Input;
    tuneRun.cycMin     = Input;
    tuneRun.cycMax     = Input;
    tuneRun.cyclesSeen = 0;
    tuneRun.samples    = 0;
    tuneRun.sumOnDt    = tuneRun.sumOffDt = 0.0f;
    tuneRun.sumAmp     = 0.0f;
    tuneRun.coolSeconds = 0.0f;
}

uint8_t tuneDuty(void) {
    if (tuneRun.phase == TuneHeat) return TUNE_HEAT_DUTY;
    if (tuneRun.phase == TuneRelay) return (tuneRun.relayOn) ? 100 : 0;
    return 0;   // TuneCool and TuneOff
}

uint8_t tunePoint(void) {
    return tuneRun.point;
}

uint8_t tuneCycles(void) {
    return tuneRun.samples;
}

float tuneTargetTemp(void) {
    return tuneRun.target;
}

/* Small helper so the guard above reads as one condition. */
static bool coolDropTooSmall(float drop) {
    return drop < TUNE_MIN_COOL_DROP;
}

/* Close the book on one working point. */
static void tuneRecordPoint(void) {
    const uint8_t p = tuneRun.point;
    const float n = (float)tuneRun.samples;

    tuneRun.pu[p]   = (tuneRun.sumOnDt + tuneRun.sumOffDt) / n;
    tuneRun.duty[p] = 100.0f * tuneRun.sumOnDt / (tuneRun.sumOnDt + tuneRun.sumOffDt);
    tuneRun.amp[p]  = tuneRun.sumAmp / n;

    /*
     * Describing function of the relay: it drives +-TUNE_RELAY_STEP percent, so
     * for a temperature swing of `amp` degC peak to peak the gain at which the
     * loop would oscillate is 4*step / (pi * amp/2).
     */
    tuneRun.ku[p] = (tuneRun.amp[p] > 0.0f)
                  ? (8.0f * TUNE_RELAY_STEP) / (3.14159265f * tuneRun.amp[p])
                  : 0.0f;
}

static void tuneStartCooling(void) {
    tuneRun.phase         = TuneCool;
    tuneRun.relayOn       = false;
    tuneRun.coolSince     = millis();
    tuneRun.coolStartTemp = Input;
}

/*
 * Turn the measurements into gains and a model, and store both.
 * Returns false - and changes nothing - if the data does not describe an oven
 * that a PID can control.
 */
static bool tuneFinish(void) {
    const float t1 = tuneRun.targets[0], t2 = tuneRun.targets[1];
    const float d1 = tuneRun.duty[0], d2 = tuneRun.duty[1];
    const float p1 = tuneRun.pu[0],   p2 = tuneRun.pu[1];
    const float ku1 = tuneRun.ku[0],  ku2 = tuneRun.ku[1];

    if (tuneRun.amp[0] < TUNE_MIN_AMP || tuneRun.amp[1] < TUNE_MIN_AMP) return false;
    if (p1 < TUNE_MIN_PERIOD_S || p2 < TUNE_MIN_PERIOD_S) return false;
    if (ku1 <= 0.0f || ku2 <= 0.0f) return false;

    const float perDeg = (d2 - d1) / (t2 - t1);
    if (perDeg < TUNE_MIN_SLOPE) return false;   // duty must rise with temperature

    /*
     * Ramp gain, from the cooling window.
     *
     *   steady state:  0 = a*duty - B*(T - ambient)  ->  duty = B*(T-ambient)/a
     *   duty curve:    dDuty/dT = B/a = perDeg
     *   cooling:       dT/dt = -B*(T - ambient), so the drop over the window is
     *                  (T_start - ambient) * (1 - e^(-B*t))
     *
     * which inverts exactly for B, without assuming the window is short.  Then
     * B/perDeg is the ramp gain a, and the duty per degC/s of ramp is 1/a.
     */
    const float startAbove = tuneRun.coolStartTemp - TUNE_AMBIENT;
    const float drop       = tuneRun.coolStartTemp - Input;

    if (coolDropTooSmall(drop)) return false;
    if (startAbove < 30.0f) return false;                 // too close to ambient to mean anything
    if (drop >= startAbove * 0.95f) return false;         // decayed away, no usable time constant

    const float b = -log(1.0f - drop / startAbove) / tuneRun.coolSeconds;   // 1/s
    if (b <= 0.0f) return false;

    const float dutyPerRate = perDeg / b;                 // % duty per degC/s
    if (dutyPerRate < TUNE_MIN_DUTY_PER_RATE || dutyPerRate > TUNE_MAX_DUTY_PER_RATE) return false;

    /*
     * Conservative gain: the lower of the two ultimate gains, so the loop is
     * stable at the temperature that is hardest to control as well.
     */
    const float ku = (ku1 < ku2) ? ku1 : ku2;
    const float pu = (p1 + p2) * 0.5f;

    const float dt = PID_SAMPLE_TIME / 1000.0f;     // PID_v1 works per sample
    const float kp = ku / TUNE_KP_DIVISOR;
    const float ki = kp * dt / (TUNE_TI_FACTOR * pu);
    float kd = kp * (TUNE_TD_FACTOR * pu) / dt;

    /*
     * Cap the derivative.  The rules want a lot of it, but PID_v1 differentiates
     * the measurement once per 200 ms sample and the MAX6675 resolves 0.25 degC,
     * so past this point the term is converting quantisation into duty jitter
     * rather than damping the loop.  The feed-forward already covers the ramp.
     */
    if (kd > TUNE_KD_MAX) kd = TUNE_KD_MAX;

    if (kp < TUNE_KP_MIN || kp > TUNE_KP_MAX) return false;
    if (ki < TUNE_KI_MIN || ki > TUNE_KI_MAX) return false;

    heaterPID.Kp = kp;
    heaterPID.Ki = ki;
    heaterPID.Kd = kd;
    savePID();

    ovenModel.magic       = OVEN_MODEL_MAGIC;
    ovenModel.refTemp     = t1;
    ovenModel.dutyAtRef   = d1;
    ovenModel.dutyPerDeg  = perDeg;
    ovenModel.dutyPerRate = dutyPerRate;
    ovenModel.ku          = ku;
    ovenModel.pu          = pu;
    saveOvenModel();
    return true;
}

/*
 * One control update (every TICKS_PER_UPDATE zero crossings, i.e. 250 ms).
 * Returns 0 while running, 1 when the model has been stored, -1 on failure.
 */
int8_t ovenTuneTick(void) {
    const uint32_t now = millis();

    if (tuneRun.phase == TuneOff) return 1;

    if (now - tuneRun.pointSince > TUNE_POINT_TIMEOUT_MS) {
        ovenTuneCancel();
        return -1;
    }

    if (tuneRun.phase == TuneHeat) {
        if (Input >= tuneRun.target - TUNE_HYST) {
            tuneRun.phase      = TuneRelay;
            tuneRun.relayOn    = true;
            tuneRun.halfSince  = now;
            tuneRun.halfTemp   = Input;
            tuneRun.cycMin     = Input;
            tuneRun.cycMax     = Input;
            tuneRun.cyclesSeen = 0;
            tuneRun.samples    = 0;
            tuneRun.sumOnDt    = tuneRun.sumOffDt = 0.0f;
            tuneRun.sumAmp     = 0.0f;
        }
        return 0;
    }

    if (tuneRun.phase == TuneCool) {
        if (now - tuneRun.coolSince < TUNE_COOL_MS) {
            return 0;
        }
        float dt = (now - tuneRun.coolSince) / 1000.0f;
        if (dt < 1.0f) dt = 1.0f;
        tuneRun.coolSeconds = dt;
        bool ok = tuneFinish();      // it validates the drop it was given
        ovenTuneCancel();
        return ok ? 1 : -1;
    }

    // TuneRelay: bang-bang around the working point, measuring the oscillation
    if (Input > tuneRun.cycMax) tuneRun.cycMax = Input;
    if (Input < tuneRun.cycMin) tuneRun.cycMin = Input;

    if (tuneRun.relayOn && Input >= tuneRun.target + TUNE_HYST) {
        tuneRun.lastOnDt = (now - tuneRun.halfSince) / 1000.0f;
        tuneRun.relayOn  = false;
        tuneRun.halfSince = now;
        tuneRun.halfTemp  = Input;
    }
    else if (!tuneRun.relayOn && Input <= tuneRun.target - TUNE_HYST) {
        tuneRun.lastOffDt = (now - tuneRun.halfSince) / 1000.0f;
        tuneRun.relayOn   = true;
        tuneRun.halfSince = now;
        tuneRun.halfTemp  = Input;

        /*
         * A full on+off cycle has just ended.  The first one is thrown away: it
         * starts wherever the heat-up left the oven and its peaks are not
         * representative of the oscillation that follows.
         */
        tuneRun.cyclesSeen++;
        if (tuneRun.cyclesSeen > 1) {
            tuneRun.sumOnDt  += tuneRun.lastOnDt;
            tuneRun.sumOffDt += tuneRun.lastOffDt;
            tuneRun.sumAmp   += tuneRun.cycMax - tuneRun.cycMin;
            tuneRun.samples++;
        }
        tuneRun.cycMin = tuneRun.cycMax = Input;

        if (tuneRun.samples >= TUNE_CYCLES) {
            tuneRecordPoint();
            tuneRun.point++;
            tuneRun.pointSince = now;

            if (tuneRun.point > 1) {
                tuneStartCooling();      // last measurement before the numbers
            }
            else {
                // next working point, from the state the oven is in right now
                tuneRun.phase      = TuneHeat;
                tuneRun.target     = tuneRun.targets[tuneRun.point];
                tuneRun.halfSince  = now;
                tuneRun.halfTemp   = Input;
                tuneRun.cycMin     = Input;
                tuneRun.cycMax     = Input;
                tuneRun.relayOn    = true;
                tuneRun.cyclesSeen = 0;
                tuneRun.samples    = 0;
                tuneRun.sumOnDt    = tuneRun.sumOffDt = 0.0f;
                tuneRun.sumAmp     = 0.0f;
            }
        }
    }

    return 0;
}

#endif // TUNER_H
