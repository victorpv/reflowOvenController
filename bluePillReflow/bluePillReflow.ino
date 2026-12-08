// ----------------------------------------------------------------------------
// Reflow Oven Controller
// (c) 2017 Debugged and restructured by David Sanz Kirbis
// (c) 2014 Karl Pitrich <karl@pitrich.com>
// (c) 2012-2013 Ed Simmons
// ----------------------------------------------------------------------------

#include "globalDefs.h"
#include "helpers.h"

//#include <eeprom.h>
#include "eepromHelpers.h"
#include <PID_v1.h>
#include <SPI.h>
#include <Adafruit_GFX.h>            // PDQ: Core graphics library
#include "TFT_ILI9163C/TFT_ILI9163C.h"
//#include "PDQ_ST7735_config.h"   // PDQ: ST7735 pins and other setup for this sketch
//#include <PDQ_ST7735.h>          // PDQ: Hardware-specific driver library
#include <Menu.h>
#include <ClickEncoder.h>
//#include <TimerOne.h>
#include "max6675.h"

#include "extEEPROM/extEEPROM.h"
#include "portMacros.h"
#include "temperature.h"

#include "UI.h"

/*
 * The oven model and the relay autotune.  Included after globalDefs/helpers/
 * eepromHelpers because it uses crc8() and the EEPROM helpers, and after UI.h
 * because the menu only raises ovenTuneRequest - the run itself is started and
 * serviced from loop(), where the PID object lives.  UI.h sees clearOvenModel()
 * through a forward declaration for the same reason.
 */
#include "tuner.h"


// ----------------------------------------------------------------------------
volatile uint32_t    timerTicks       = 0;
volatile uint8_t     phaseCounter     = 0;
static const uint8_t TIMER1_PERIOD_US = 100;

/*
 * Heater fail-safe: how long zeroCrossTicks may stay frozen before the
 * zero-crossing signal is treated as lost.  500 ticks at 100 us = 50 ms,
 * i.e. about five mains half-cycles at 50 Hz.
 */
static const uint16_t ZX_TIMEOUT_TICKS = 500;
volatile bool         zeroCrossLost    = false;   // written by timerIsr()

// heater stall detector state, see the guard in loop()
static bool     stallActive = false;
static uint32_t stallSince  = 0;
static float    stallTemp   = 0;
// ----------------------------------------------------------------------------
uint32_t lastUpdate        = 0;
uint32_t lastDisplayUpdate = 0;
State    previousState     = Idle;
bool     stateChanged      = false;
uint32_t stateChangedTicks = 0;
// ----------------------------------------------------------------------------
// PID

PID PID_1(&Input, &Output, &Setpoint, heaterPID.Kp, heaterPID.Ki, heaterPID.Kd, DIRECT);


/*************************************/


/*************************************/


typedef struct {
    float temp;
    uint16_t ticks;
} Temp_t;

Temp_t airTemp[NUM_TEMP_READINGS];

float readingsT1[NUM_TEMP_READINGS]; // the readings used to make a stable temp rolling average
float runningTotalRampRate;
float rateOfRise = 0;          // the result that is displayed
float totalT1 = 0;             // the running total
float averageT1 = 0;           // the average
uint8_t idx = 0;              // the index of the current reading
uint8_t thermocoupleErrorCount;


// ----------------------------------------------------------------------------
// Ensure that Solid State Relais are off when starting
//
void setupPins(void) {

    pinAsOutput(PIN_HEATER);
    digitalWrite(PIN_HEATER, HEATER_OFF);

    pinAsOutput(PIN_FAN);
    digitalWrite(PIN_FAN, FAN_OFF);

    pinAsInputPullUp(PIN_ZX);
    pinAsOutput(PIN_TC_CS);
    pinAsOutput(PIN_LCD_CS);
    pinAsOutput(PIN_TC_CS);
#ifdef WITH_BEEPER
    pinAsOutput(PIN_BEEPER);
#endif

}
// ----------------------------------------------------------------------------
void killRelayPins(void) {
    Timer1.pause();
    detachInterrupt(INT_ZX);
    /*
     * TODO: should be low to turn off,inconsistent with above
     */
    digitalLow(PIN_FAN);
    digitalWrite(PIN_HEATER, HEATER_OFF);
    //PORTD |= (1 << PIN_HEATER) | (1 << PIN_FAN); // off
}

// ----------------------------------------------------------------------------
// wave packet control: only turn the solid state relays on for a percentage
// of complete sinusoids (i.e. 1x 360°)

#define CHANNELS       2
#define CHANNEL_HEATER 0
#define CHANNEL_FAN    1

typedef struct Channel_s {
    volatile uint8_t target; // percentage of on-time
    uint8_t state;           // current state counter
    uint32_t next;            // when the next change in output shall occur
    bool action;             // hi/lo active
    uint8_t pin;             // io pin of solid state relais
} Channel_t;

Channel_t Channels[CHANNELS] = {
    // heater
    { 0, 0, 0, false, PIN_HEATER },
    // fan
    { 0, 0, 0, false, PIN_FAN }
};

// delay to align relay activation with the actual zero crossing
uint16_t zxLoopDelay = 0;

#ifdef WITH_CALIBRATION
// calibrate zero crossing: how many timerIsr happen within one zero crossing
#define zxCalibrationLoops 128
struct {
    volatile int8_t iterations;
    volatile uint8_t measure[zxCalibrationLoops];
} zxLoopCalibration = {
    0, {}
};
#endif

// ----------------------------------------------------------------------------
//                             ZERO CROSSING ISR
// ----------------------------------------------------------------------------
// Zero Crossing ISR; per ZX, process one channel per interrupt only
// NB: use native port IO instead of digitalWrite for better performance
void zeroCrossingIsr(void) {
    static uint8_t ch = 0;

    // reset phase control timer
    phaseCounter = 0;

    /* This would serve to resynch the timerIsr with the zero crossing
  Timer1.pause();
  Timer1.setCount(0);
  Timer1.refresh();
  Timer1.resume();
     */

    zeroCrossTicks++;

    // calculate wave packet parameters
    Channels[ch].state += Channels[ch].target;
    if (Channels[ch].state >= 100) {
        Channels[ch].state -= 100;
        Channels[ch].action = false;
    }
    else {
        Channels[ch].action = true;
    }
    Channels[ch].next = timerTicks + zxLoopDelay; // delay added to reach the next zx

    ch = ((ch + 1) % CHANNELS); // next channel

#ifdef WITH_CALIBRATION
    if (zxLoopCalibration.iterations < zxCalibrationLoops) {
        zxLoopCalibration.iterations++;
    }
#endif
}

// ----------------------------------------------------------------------------
//                                    TIMER ISR
// ----------------------------------------------------------------------------
// timer interrupt handling

void timerIsr(void) { // ticks with 100µS
    static uint32_t lastTicks      = 0;
    static uint32_t zxLastSeen     = 0;
    static uint16_t zxStaleTicks   = 0;
    static bool     zxFaultLatched = false;

    /*
     * Zero-crossing fail-safe.
     *
     * The wave packet state machine is driven entirely by zeroCrossingIsr(): that
     * is what recomputes Channels[HEATER].next.  If the pulses stop, `next` is
     * never updated again, the toggle condition below can never become true, and
     * the SSR is left holding whatever it was last written as - which may be ON.
     * Count how long zeroCrossTicks has been frozen and, past the timeout, drive
     * the heater off and refuse to touch it again until the pulses return.
     */
    if (zeroCrossTicks != zxLastSeen) {
        zxLastSeen   = zeroCrossTicks;
        zxStaleTicks = 0;
    }
    else if (zxStaleTicks < ZX_TIMEOUT_TICKS) {
        zxStaleTicks++;
    }

    zeroCrossLost = (zxStaleTicks >= ZX_TIMEOUT_TICKS);

    // phase control for the fan
    if (++phaseCounter > 90) {
        phaseCounter = 0;
    }

    if (phaseCounter > Channels[CHANNEL_FAN].target) {
        digitalWrite(Channels[CHANNEL_FAN].pin, FAN_OFF);
    }
    else {
        digitalWrite(Channels[CHANNEL_FAN].pin, FAN_ON);
    }

    // wave packet control for heater
    if (zeroCrossLost) {
        // Latched off: one write on entry, and the toggle below is skipped
        // entirely so nothing can turn the element back on.
        if (!zxFaultLatched) {
            digitalWrite(Channels[CHANNEL_HEATER].pin, HEATER_OFF);
            zxFaultLatched = true;
        }
    }
    else {
        zxFaultLatched = false;

        if (Channels[CHANNEL_HEATER].next > lastTicks // FIXME: this looses ticks when overflowing
            && timerTicks > Channels[CHANNEL_HEATER].next)
        {
            if (Channels[CHANNEL_HEATER].action) digitalWrite(Channels[CHANNEL_HEATER].pin, HEATER_OFF); //digitalWriteFast(Channels[CHANNEL_HEATER].pin, HIGH);
            else digitalWrite(Channels[CHANNEL_HEATER].pin, HEATER_ON);//digitalWriteFast(Channels[CHANNEL_HEATER].pin, LOW);
            lastTicks = timerTicks;
        }
    }

    // handle encoder + button
    if (!(timerTicks % 10)) {
        Encoder.service();
    }
#ifdef FAKE_HW
    /*
     * Fake zero crossings, for bench testing without mains.  Only compiled in when
     * FAKE_HW is defined in config.h: with the real detector connected this ran in
     * parallel with it, which roughly doubled TICKS_PER_SEC and made every profile
     * run about twice as fast.  It also kept zeroCrossTicks advancing after a real
     * detector failure, which masked the fail-safe in timerIsr().
     */
    if (!(timerTicks % 83)) {
        zeroCrossingIsr();
    }
#endif

    timerTicks++;

#ifdef WITH_CALIBRATION
    if (zxLoopCalibration.iterations < zxCalibrationLoops) {
        zxLoopCalibration.measure[zxLoopCalibration.iterations]++;
    }
#endif
}
// ----------------------------------------------------------------------------
void abortWithError(int error) {
    killRelayPins();
    displayError(error);
}
// ----------------------------------------------------------------------------

void setup() {
#ifdef SERIAL_VERBOSE
    Serial.begin(115200);
    Serial.println("Reflow controller started");
#endif

    /*
     * A watchdog reset leaves the GPIOs floating until setupPins() runs, and a
     * floating gate driver can switch the element on.  Drive both outputs off
     * before anything slow happens.
     */
    pinAsOutput(PIN_HEATER);
    digitalWrite(PIN_HEATER, HEATER_OFF);
    pinAsOutput(PIN_FAN);
    digitalWrite(PIN_FAN, FAN_OFF);

    setupPins();

    setupTFT();

    myEEPROM.begin(myEEPROM.twiClock100kHz);

    if (firstRun()) {
        factoryReset();
        profileLoadFailed = !loadProfileChecked(0);
    }
    else {
        loadLastUsedProfile();   // falls back to the built-in profile if the CRC fails
    }
    thermocouple.begin(PIN_TC_CS, 0);

    do {
        // wait for MAX chip to stabilize
        delay(500);
        readThermocouple();
    }
    while ((tcStat > 0) && (thermocoupleErrorCount++ < TC_ERROR_TOLERANCE));


    if ((tcStat != 0) || (thermocoupleErrorCount  >= TC_ERROR_TOLERANCE)) {
        abortWithError(tcStat);
    }

    // initialize moving average filter
    runningTotalRampRate = temperature * NUM_TEMP_READINGS;
    for(int i = 0; i < NUM_TEMP_READINGS; i++) {
        airTemp[i].temp = temperature;
    }

    loadFanSpeed();
    loadPID();
    loadOvenModel();

    /*
     * The PID is a trim on top of the model's feed-forward, so it has to be able
     * to subtract as well as add: a negative output means "less duty than the
     * model asks for", which is how it corrects an oven that runs hot.
     */
    PID_1.SetOutputLimits(-100, 100);
    PID_1.SetSampleTime(PID_SAMPLE_TIME);
    PID_1.SetMode(AUTOMATIC);

    delay(1000);

#ifdef WITH_BEEPER
    tone(PIN_BEEPER,BEEP_FREQ,100);
    if (profileLoadFailed) {
        // the stored profile was unusable and the built-in one is in use
        delay(150);
        tone(PIN_BEEPER,BEEP_FREQ,500);
    }
#endif

#ifdef WITH_SPLASH
    displaySplash();
#endif


#ifdef WITH_CALIBRATION
    tft.setCursor(7, 99);
    tft.print("Calibrating... ");
    delay(400);

    // FIXME: does not work reliably
    while (zxLoopDelay == 0) {
        if (zxLoopCalibration.iterations == zxCalibrationLoops) { // average tick measurements, dump 1st value
            for (int8_t l = 0; l < zxCalibrationLoops; l++) {
                zxLoopDelay += zxLoopCalibration.measure[l];
            }
            zxLoopDelay /= zxCalibrationLoops;
            zxLoopDelay -= 10; // compensating loop runtime
        }
    }
    tft.print(zxLoopDelay);
#else
    zxLoopDelay = DEFAULT_LOOP_DELAY;
#endif

    //  setupMenu();
    menuExit(Menu::actionDisplay); // reset to initial state
    MenuEngine.navigate(&miCycleStart);
    currentState = Settings;
    menuUpdateRequest = true;

    Timer1.pause();
    Timer1.setCount(0);
    Timer1.setPeriod(TIMER1_PERIOD_US);
    Timer1.refresh();
    Timer1.attachInterrupt(0, &timerIsr);
    Timer1.resume();

    attachInterrupt(INT_ZX, zeroCrossingIsr, RISING);
    delay(100);

#ifdef WITH_WATCHDOG
    /*
     * Started last: the thermocouple stabilise loop above can block for seconds
     * on its own, and the watchdog cannot be stopped once it is running.
     */
    iwdg_init(IWDG_PRE_32, IWDG_RELOAD);
#endif
}

uint32_t lastCycleTicks;
//uint32_t lastSoakTicks;
/*
void updateRampSetpoint(bool down = false) {
  if (zeroCrossTicks > lastCycleTicks + TICKS_PER_UPDATE) {
    //float rate = (down) ? activeProfile.rampDownRate : activeProfile.rampUpRate;
    //Setpoint += (rate / (float)TICKS_PER_SEC * (zeroCrossTicks - lastRampTicks)) * ((down) ? -1 : 1);
    Setpoint += (targetRate / (float)TICKS_PER_SEC * (zeroCrossTicks - lastCycleTicks)) * ((down) ? -1 : 1);
    lastCycleTicks = zeroCrossTicks;
  }
}
 */

/*
 * Ramp control.
 *
 * Setpoint used to be walked towards the stage target at targetRate no matter
 * what the oven was doing.  A toaster oven cannot follow 2-3 degrees a second,
 * so the error - and with it the integral term of PID_v1, which has no
 * anti-windup of its own - grew for the whole ramp and then had to be unwound at
 * the top.  That is where most of the overshoot comes from.
 *
 * rampPos is where the profile says we should be.  The PID sees Setpoint, held
 * within reach of the measured temperature:
 *
 *   - lead:   Setpoint runs at most RAMP_MAX_LEAD degrees ahead of Input, so the
 *             error the integrator can accumulate stays bounded;
 *   - cut:    once one lookahead of ramp travel would reach the target, the lead
 *             drops to RAMP_CUT_LEAD, so the last few degrees are approached with
 *             a small steady error instead of a large one and less heat has to be
 *             taken back out afterwards.  The lead is never zero: a zero error
 *             leaves the oven coasting and can strand a stage short of its target.
 *
 * Stage transitions wait for rampPos, which the lead does not affect.
 */
static float rampPos    = 0;   // unconstrained ramp position
static float rampTarget = 0;   // where the current ramp ends

void startRamp(float target) {
    rampPos    = Setpoint;
    rampTarget = target;
}

void updateSetpoint(bool down = false) {
    if (zeroCrossTicks > lastCycleTicks + TICKS_PER_UPDATE) {
        float step = targetRate / (float)TICKS_PER_SEC * (zeroCrossTicks - lastCycleTicks);
        rampPos += (down) ? -step : step;
        lastCycleTicks = zeroCrossTicks;
    }

    if ((down) ? (rampPos < rampTarget) : (rampPos > rampTarget)) {
        rampPos = rampTarget;
    }

    float lead = RAMP_MAX_LEAD;
    if ((down) ? ((Input - targetRate * RAMP_CUT_LOOKAHEAD_S) <= rampTarget)
               : ((Input + targetRate * RAMP_CUT_LOOKAHEAD_S) >= rampTarget)) {
        lead = RAMP_CUT_LEAD;
    }

    Setpoint = (down) ? max(rampPos, Input - lead) : min(rampPos, Input + lead);
}

// ----------------------------------------------------------------------------


// ----------------------------------------------------------------------------


// ----------------------------------------------------------------------------

/*
 * What the autotune found.  Held on screen for a few seconds: the process
 * display redraws as soon as the state machine moves to CoolDown.  The watchdog
 * is fed during the wait, otherwise the blocking delay would reset the board.
 */
void showTuneResult(bool ok) {
    tft.fillScreen(WHITE);
    tft.setTextSize(1);
    tft.setTextColor(BLACK, WHITE);
    tft.setCursor(4, 4);

    if (ok) {
        tft.print("Autotune done");
        tft.setCursor(4, 20);  tft.print("Kp ");  printFloat(heaterPID.Kp, 2);
        tft.setCursor(4, 32);  tft.print("Ki ");  printFloat(heaterPID.Ki, 3);
        tft.setCursor(4, 44);  tft.print("Kd ");  printFloat(heaterPID.Kd, 2);
        tft.setCursor(4, 62);  tft.print("Ku ");  printFloat(ovenModel.ku, 1);
        tft.print(" Pu "); printFloat(ovenModel.pu, 0); tft.print("s");
        tft.setCursor(4, 74);  tft.print("Duty "); printFloat(ovenModel.dutyPerDeg, 1);
        tft.print("%/C, ");
        tft.print("max ramp ");
        printFloat(maxFeasibleRate(activeProfile.peakTemp), 1);
        tft.print("C/s");
    }
    else {
        tft.print("Autotune failed");
        tft.setCursor(4, 24);  tft.print("The oven did not");
        tft.setCursor(4, 36);  tft.print("oscillate as expected,");
        tft.setCursor(4, 48);  tft.print("so the gains and the");
        tft.setCursor(4, 60);  tft.print("model were left as they");
        tft.setCursor(4, 72);  tft.print("were.");
    }

    for (uint8_t i = 0; i < 8; i++) {
        WDT_FEED();
        delay(500);
    }
}

void loop(void) 
{
#ifdef WITH_WATCHDOG
    iwdg_feed();   // nothing but a working loop() keeps the MCU out of reset
#endif

    // --------------------------------------------------------------------------
    // autotune handover
    //
    // The menu only raises the request; the run is started here, because the PID
    // object and the heater output mapping live in this file.
    if (ovenTuneRequest) {
        ovenTuneRequest = false;
        startOvenTune();
        trackErrorMax = 0;
        Output = 0;
        heaterValue = 0;
        PID_1.SetMode(MANUAL);      // the tuner drives the element itself
    }

    /*
     * Any other way out of Tune (a click turns it into CoolDown) must stop the
     * element here: nothing else would, because the tuner is not being ticked.
     */
    if (ovenTuneActive() && currentState != Tune) {
        ovenTuneCancel();
        Output = 0;
        heaterValue = 0;
        PID_1.SetControllerDirection(REVERSE);
        PID_1.SetTunings(fanPID.Kp, fanPID.Ki, fanPID.Kd);
        PID_1.SetMode(AUTOMATIC);
    }

    // --------------------------------------------------------------------------
    // zero-crossing fail-safe, part two: report a sustained loss.
    //
    // This check has to live outside the tick-gated block further down, because a
    // lost zero crossing freezes zeroCrossTicks - which is exactly what that block
    // waits on, so it would never run again.
    //
    static uint32_t zxLostSince = 0;
    if (zeroCrossLost && currentState > UIMenuEnd && currentState != Complete) {
        /*
         * Only an actual run is aborted.  Sitting in the menu with no mains (bench
         * work over USB) is harmless, because timerIsr() already holds the heater
         * off for as long as the sync is missing.
         */
        if (zxLostSince == 0) {
            zxLostSince = millis();
        }
        else if (millis() - zxLostSince > 1000) {
            abortWithError(ERROR_ZX_LOST);   // displayError() halts
        }
    }
    else {
        zxLostSince = 0;
    }

    // --------------------------------------------------------------------------
    // handle encoder
    //
    encMovement = Encoder.getValue();
    if (encMovement) {
        encAbsolute += encMovement;
        if (currentState == Settings) {
            MenuEngine.navigate((encMovement > 0) ? MenuEngine.getNext() : MenuEngine.getPrev());
            menuUpdateRequest = true;
        }
    }

    // --------------------------------------------------------------------------
    // handle button
    //
    switch (Encoder.getButton()) {
    case ClickEncoder::Clicked:
        if (currentState == Complete) { // at end of cycle; reset at click
            menuExit(Menu::actionDisplay); // reset to initial state
            MenuEngine.navigate(&miCycleStart);
            currentState = Settings;
            menuUpdateRequest = true;
        }
        else if (currentState < UIMenuEnd) {
            menuUpdateRequest = true;
            MenuEngine.invoke();
        }
        else if (currentState > UIMenuEnd) {
            currentState = CoolDown;
        }
        break;

    case ClickEncoder::DoubleClicked:
        if (currentState < UIMenuEnd) {
            /*
             * if (MenuEngine.getParent() != &Menu::NullItem)
             */
            if (MenuEngine.getParent() != &Menu::NullItem) {
                MenuEngine.navigate(MenuEngine.getParent());
                menuUpdateRequest = true;
            }
        }
        break;
    }

    // --------------------------------------------------------------------------
    // update current menu item while in edit mode
    //
    if (currentState == Edit) {
        if (MenuEngine.currentItem != &Menu::NullItem) {
            MenuEngine.executeCallbackAction(Menu::actionDisplay);
        }
    }

    // --------------------------------------------------------------------------
    // handle menu update
    //
    if (menuUpdateRequest) {
        menuUpdateRequest = false;
        if (currentState < UIMenuEnd && !encMovement && currentState != Edit && previousState != Edit) { // clear menu on child/parent navigation
            tft.fillScreen(WHITE);
        }
        MenuEngine.render(renderMenuItem, menuItemsVisible);
    }

    // --------------------------------------------------------------------------
    // track state changes
    //
    if (currentState != previousState) {
        stateChangedTicks = zeroCrossTicks;
        stateChanged = true;
        previousState = currentState;
    }

    // --------------------------------------------------------------------------

    if (zeroCrossTicks - lastUpdate >= TICKS_PER_UPDATE) {
        uint32_t deltaT = zeroCrossTicks - lastUpdate;
        lastUpdate = zeroCrossTicks;


        readThermocouple(); // should be sufficient to read it every 250ms or 500ms


        if (tcStat > 0) {
            /*
             * Accumulate consecutive failures and abort once the tolerance is used
             * up.  The old `else thermocoupleErrorCount = 0;` reset the counter on
             * every failure below the threshold, so it could only ever reach 1 and
             * abortWithError() was unreachable from here.
             */
            if (thermocoupleErrorCount < 255) {
                thermocoupleErrorCount++;
            }
            if ((thermocoupleErrorCount > TC_ERROR_TOLERANCE) && (currentState != Edit)) {
                abortWithError(tcStat);
            }
        }
        else {
            thermocoupleErrorCount = 0;
#if 0 // verbose thermocouple error bits
            tft.setCursor(10, 40);
            for (uint8_t mask = B111; mask; mask >>= 1) {
                tft.print(mask & tSensor.stat ? '1' : '0');
            }
#endif
            // rolling average of the temp T1 and T2
            totalT1 -= readingsT1[idx];       // subtract the last reading
            readingsT1[idx] = temperature;
            totalT1 += readingsT1[idx];       // add the reading to the total
            idx = (idx + 1) % NUM_TEMP_READINGS;  // next position
            /* todo: is this float casting needed really?
             *
             */
            averageT1 = totalT1 / (float)NUM_TEMP_READINGS;  // calculate the average temp

            // need to keep track of a few past readings in order to work out rate of rise
            for (int i = 1; i < NUM_TEMP_READINGS; i++) { // iterate over all previous entries, moving them backwards one index
                airTemp[i - 1].temp = airTemp[i].temp;
                airTemp[i - 1].ticks = airTemp[i].ticks;
            }

            airTemp[NUM_TEMP_READINGS - 1].temp = averageT1; // update the last index with the newest average
            airTemp[NUM_TEMP_READINGS - 1].ticks = (uint16_t)deltaT;

            // calculate rate of temperature change
            uint32_t collectTicks = 0;
            for (int i = 0; i < NUM_TEMP_READINGS; i++) {
                collectTicks += airTemp[i].ticks;
            }
            float tempDiff = (airTemp[NUM_TEMP_READINGS - 1].temp - airTemp[0].temp);
            float timeDiff = collectTicks / (float)(TICKS_PER_SEC);

            rampRate = tempDiff / timeDiff;

            Input = airTemp[NUM_TEMP_READINGS - 1].temp; // update the variable the PID reads

#ifdef SERIAL_VERBOSE
            Serial.write((uint8_t)Input);
#endif
        }
        // display update
        if (zeroCrossTicks - lastDisplayUpdate >= TICKS_TO_REDRAW) {
            lastDisplayUpdate = zeroCrossTicks;
            if (currentState > UIMenuEnd) {
                updateProcessDisplay();
            }
            else displayThermocoupleData(1, tft.height()-16);
        }

        /*
         * Runaway and element-failure guards.  These replace the two commented-out
         * checks further down and are deliberately slack, so a normal bake cannot
         * trip them.
         */
        if (   currentState == RampToSoak || currentState == Soak
            || currentState == RampUp     || currentState == Peak
            || currentState == RampDown)
        {
            /*
             * Runaway: well above the profile peak, so something is heating when
             * it should not be.
             */
            if (averageT1 > (float)activeProfile.peakTemp + OVERTEMP_MARGIN) {
                abortWithError(ERROR_OVERTEMP);
            }

            /*
             * Stall: the heater has been driven hard for a whole window and the
             * oven has not warmed, so the element, the SSR or the thermocouple is
             * not responding.  Duty is low or zero in the other states, which
             * clears the detector.
             */
            if (heaterValue >= STALL_MIN_DUTY) {
                if (!stallActive) {
                    stallActive = true;
                    stallSince  = millis();
                    stallTemp   = averageT1;
                }
                else if (millis() - stallSince >= STALL_WINDOW_MS) {
                    if ((averageT1 - stallTemp) < STALL_MIN_RISE) {
                        abortWithError(ERROR_FOLLOW_HEAT);
                    }
                    stallSince = millis();
                    stallTemp  = averageT1;
                }
            }
            else {
                stallActive = false;
            }
        }
        else {
            stallActive = false;
        }

        /*
         * Profile tracking quality.  rampPos is where the profile says the oven
         * should be, so the distance to the measured temperature is what
         * "following the profile" actually means.  Reported when the cycle ends.
         */
        if (   currentState == RampToSoak || currentState == Soak
            || currentState == RampUp     || currentState == Peak
            || currentState == RampDown) {
            float trackErr = averageT1 - rampPos;
            if (trackErr < 0) trackErr = -trackErr;
            if (trackErr > trackErrorMax) trackErrorMax = trackErr;
        }

        switch (currentState) {
        case RampToSoak:
            if (stateChanged) {
                lastCycleTicks = zeroCrossTicks;
                stateChanged = false;
                Output = 50;
                trackErrorMax = 0;
                PID_1.SetMode(AUTOMATIC);
                PID_1.SetControllerDirection(DIRECT);
                PID_1.SetTunings(heaterPID.Kp, heaterPID.Ki, heaterPID.Kd);
                Setpoint = Input;
#ifdef WITH_BEEPER
                tone(PIN_BEEPER,BEEP_FREQ,100);
#endif
                targetRate = activeProfile.rampUpRate;
                startRamp(activeProfile.soakTempA);
            }

            updateSetpoint();

            if (rampPos >= activeProfile.soakTempA - 1) {
                currentState = Soak;
            }
            break;

        case Soak:
            if (stateChanged) {
                lastCycleTicks = zeroCrossTicks;
                stateChanged = false;
                Setpoint = activeProfile.soakTempA;
                targetRate = (activeProfile.soakTempB-activeProfile.soakTempA)/(float)activeProfile.soakDuration;
                startRamp(activeProfile.soakTempB);
            }

            /*
             * Step the setpoint once per update and return, so the PID, the
             * thermocouple read and the display all keep running.  This used to be
             * a `while (Setpoint < soakTempB)` spin that blocked loop() for the
             * whole soak duration with the heater frozen at its last duty cycle.
             */
            updateSetpoint();

            /*
             * If we have been at least the minimum time in soak mode and have reached soakTemB
             * move to the next stage
             */
            if ((rampPos >= activeProfile.soakTempB) &&
                (averageT1 >= activeProfile.soakTempB) &&
                (zeroCrossTicks - stateChangedTicks >= (uint32_t)activeProfile.soakDuration * TICKS_PER_SEC)) {
                currentState = RampUp;
            }
            break;

        case RampUp:
            if (stateChanged) {
                stateChanged = false;
                lastCycleTicks = zeroCrossTicks;
                targetRate = min(2 * activeProfile.rampUpRate, 3.0f); // changed to increase speed in rampup to peak
                //targetRate = activeProfile.rampUpRate;
                startRamp(activeProfile.peakTemp);
            }

            /* Step once per update; never block loop() here (see Soak). */
            updateSetpoint();

            /*
             * Switch to Peak stage when current temperature is within 5 degrees.
             */
            if (averageT1 >= activeProfile.peakTemp - 5) {
            //if (Setpoint >= activeProfile.peakTemp - 1) {
                Setpoint = activeProfile.peakTemp;
                currentState = Peak;
            }
            break;

        case Peak:
            if (stateChanged) {
                stateChanged = false;
                Setpoint = activeProfile.peakTemp;
            }

            if (zeroCrossTicks - stateChangedTicks >= (uint32_t)activeProfile.peakDuration * TICKS_PER_SEC) {
                currentState = RampDown;
            }
            break;

        case RampDown:
            if (stateChanged) {
                stateChanged = false;
                lastCycleTicks = zeroCrossTicks;
                PID_1.SetControllerDirection(REVERSE);
                PID_1.SetTunings(fanPID.Kp, fanPID.Ki, fanPID.Kd);
                targetRate = activeProfile.rampDownRate;
                Setpoint = activeProfile.peakTemp - 15; // get it all going with a bit of a kick! v sluggish here otherwise, too hot too long
                startRamp(idleTemp);
#ifdef WITH_BEEPER
                tone(PIN_BEEPER,BEEP_FREQ,3000);  // Beep as a reminder that CoolDown starts (and maybe open up the oven door for fast enough cooldown)
#endif
#ifdef WITH_SERVO       
                // TODO: implement servo operated lid
#endif   
            }

            updateSetpoint(true);

            if (rampPos <= idleTemp) {
                currentState = CoolDown;
            }
            break;
        case CoolDown:
            if (stateChanged) {
                stateChanged = false;
                PID_1.SetControllerDirection(REVERSE);
                PID_1.SetTunings(fanPID.Kp, fanPID.Ki, fanPID.Kd);
                Setpoint = idleTemp;

            }

            if (Input < (idleTemp + 5)) {
                currentState = Complete;
                PID_1.SetMode(MANUAL);
                Output = 0;
#ifdef WITH_BEEPER
                tone(PIN_BEEPER,BEEP_FREQ,500);  //End Beep
                WDT_FEED();
                delay(1500);
                tone(PIN_BEEPER,BEEP_FREQ,500);
                WDT_FEED();
                delay(1500);
                tone(PIN_BEEPER,BEEP_FREQ,1500);
#endif
            }
            break;

        case Tune: {
            /*
             * One relay-autotune step per control update.  It only returns when
             * the run is over, one way or the other, so the oven is never left
             * being driven by a tuner that has stopped thinking.
             */
            int8_t tuneResult = ovenTuneTick();
            if (tuneResult != 0) {
                Output = 0;
                heaterValue = 0;
                /*
                 * The result screen blocks for a few seconds.  Kill the element
                 * now, or it sits at whatever the last relay tick latched.
                 */
                Channels[CHANNEL_HEATER].target = 0;
                digitalWrite(Channels[CHANNEL_HEATER].pin, HEATER_OFF);
                PID_1.SetControllerDirection(REVERSE);
                PID_1.SetTunings(fanPID.Kp, fanPID.Ki, fanPID.Kd);
                PID_1.SetMode(AUTOMATIC);
                showTuneResult(tuneResult > 0);
                currentState = CoolDown;
            }
            break;
        }
        }
    }

    // safety check that we're not doing something stupid.
    // if the thermocouple is wired backwards, temp goes DOWN when it increases
    // during cooling, the t962a lags a long way behind, hence the hugely lenient cooling allowance.
    // both of these errors are blocking and do not exit!
    /*
     * The 50-degree following-error checks that used to live here are now the
     * runaway / stall guards above the state machine: comparing against the
     * ramping Setpoint aborts a legitimate ramp, and against a zeroed Setpoint it
     * aborts every cooldown.
     */

    PID_1.Compute();

    /*
     * Feed-forward: the model knows what duty holds the setpoint and what extra
     * buys the current ramp rate, so the PID only has to correct the difference.
     * That is what keeps the integrator from winding up during a ramp.  With no
     * model stored both terms are zero and this is a plain PID again.
     */
    float ff = feedForwardDuty(Setpoint, targetRate);

    // decides which control signal is fed to the output for this cycle
    if (currentState == Tune) {
        heaterValue = tuneDuty();     // the relay autotune owns the element
        fanValue    = fanAssistSpeed;
    }
    else if (   currentState != RampDown
        && currentState != CoolDown
        && currentState != Settings
        && currentState != Complete
        && currentState != Idle
        && currentState != Edit)
    {
        float duty = Output + ff;
        if (duty < 0.0f)   duty = 0.0f;
        if (duty > 100.0f) duty = 100.0f;
        heaterValue = (uint8_t)duty;
        fanValue = fanAssistSpeed;
    }
    else {
        heaterValue = 0;
        // cooling: the PID output is the fan, and it cannot be negative
        float fan = Output;
        if (fan < 0.0f)   fan = 0.0f;
        if (fan > 100.0f) fan = 100.0f;
        fanValue = (uint8_t)fan;
    }

    Channels[CHANNEL_HEATER].target = heaterValue;

    /*
     * Fan speed.  fanValue is 0-100 % and timerIsr() holds the fan on while
     * phaseCounter <= target over a 91-tick window, so a larger target is more
     * on-time.  This was `90 - fanTmp`, which inverted the control: 0 % ran the
     * fan flat out and 100 % stopped it.
     *
     * Resolution is one tick in 91 (about 1 %), so 0 % still leaves a single tick
     * of conduction - far too short to drive a triac or turn a fan.
     */
    float fanTmp = (fanValue * 90.0) / 100.0; // 0-100% -> 0-90° phase control
    if (fanTmp > 90.0) fanTmp = 90.0;         // fanValue is 0-100, so this is belt and braces
    Channels[CHANNEL_FAN].target = (uint8_t)fanTmp;
}


void saveProfile(unsigned int targetProfile, bool quiet) {
    activeProfileId = targetProfile;

    if (!quiet) {
        memoryFeedbackScreen(activeProfileId, false);
    }
    saveParameters(activeProfileId); // activeProfileId is modified by the menu code directly, this method is called by a menu action

    if (!quiet) delay(500);
}


bool firstRun() { 
#ifndef ALWAYS_FIRST_RUN

    // if all bytes of a profile in the middle of the eeprom space are 255, we assume it's a first run
    unsigned int offset = (2) * sizeof(profile_t);

    for (uint16_t i = offset; i < offset + sizeof(profile_t); i++) {
        if (myEEPROM.read(i) != 255) {
            return false;
        }
    }
#endif
    return true;
}


// ------
