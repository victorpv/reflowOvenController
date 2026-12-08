#ifndef CONFIG_H
#define CONFIG_H



//#define ALWAYS_FIRST_RUN
//#define FAKE_HW 1
// PID autotuning is built in now: menu -> PID Settings -> Autotune Oven (see tuner.h).
#define WITH_BEEPER // Enables Beeper
//#define WITH_SERVO // Enables Lid opening Servo (not yet implemented)
//#define SERIAL_VERBOSE
#define WITH_CHECKSUM 1 // Check checksum in the profiles.


// run a calibration loop that measures how many timer ticks occur between 2 zero corssings
// FIXME: does not work reliably at the moment, so a oscilloscope-determined value is used.
//#define WITH_CALIBRATION 1 // loop timing calibration
#define MAINS_60HZ true // define this if your power is 60hz for proper timing otherwise comment out this line for 50hz
//#define MAINS_50HZ true // define this if your power is 60hz for proper timing otherwise comment out this line for 50hz



// ----------------------------------------------------------------------------

#define WITH_SPLASH 1


static const uint8_t PIN_LCD_CS   = PB12;
static const uint8_t PIN_LCD_DC   = PB1;
static const uint8_t PIN_LCD_RST  = PB8;
static const uint8_t LCD_ROTATION = 3; // 0/2-> portrait, 1/3-> landscape

/*
 * Reserver pins:
 * PB7 i2c1 SDA     EEPROM
 * PB6 i2c1 SCL     EEPROM
 * PB15 SPI2 MOSI   LCD
 * PB13 SPI2 CLK    LCD
 * PB12 SPI2 MISO   (not used)
 */

static const uint8_t PIN_TC_CS   = PA4;
static const uint8_t PIN_TC_DO   = PA7;
static const uint8_t PIN_TC_CLK  = PA5;
static const uint8_t PIN_HEATER = PA8; //
static const uint8_t PIN_FAN    = PA9; //
static const uint8_t PIN_BEEPER = PB9; // Beeper Out
// --- encoder
static const uint8_t PIN_ENC_A           = PA2; //
static const uint8_t PIN_ENC_B           = PA3; //
static const uint8_t PIN_ENC_BTN         = PA1; //
static const uint8_t ENC_STEPS_PER_NOTCH = 4;
static const boolean IS_ENC_ACTIVE       = false; // encoder module actively fed with VCC ( seems to works bad if set to true )

static const uint16_t BEEP_FREQ = 1976; // B6 note

static const uint8_t PIN_ZX = PA10; // pin for zero crossing detector
static const uint8_t INT_ZX = PIN_ZX; // interrupt for zero crossing detector

static const uint8_t NUM_TEMP_READINGS  = 5;
static const uint8_t TC_ERROR_TOLERANCE = 5; // allow for n consecutive errors due to noisy power supply before bailing out
static const float   TEMP_COMPENSATION  = 1.0; // correction factor to match temperature measured with other device

/*
 * Ramp limits, used by updateSetpoint().
 */
static const float RAMP_MAX_LEAD        = 15.0; // degrees the setpoint may run ahead of the oven
static const float RAMP_CUT_LEAD        = 3.0;  // ...and once the target is within one lookahead
static const float RAMP_CUT_LOOKAHEAD_S = 10.0; // seconds of ramp travel that arms the reduced lead

/*
 * Runaway / stall guard thresholds, used by the checks in loop().
 * Deliberately slack: a normal bake must not be able to trip them.
 */
static const float    OVERTEMP_MARGIN = 50.0;   // degrees above the profile peak before aborting
static const uint8_t  STALL_MIN_DUTY  = 50;     // heater duty (%) considered "driving hard"
static const uint32_t STALL_WINDOW_MS = 60000;  // how long to wait for the oven to respond
static const float    STALL_MIN_RISE  = 5.0;    // degrees it must gain in that window

/*
 * Independent watchdog.  loop() feeds it, so a firmware hang - a TFT or I2C
 * stall, a menu state that never returns - resets the MCU instead of leaving
 * the solid state relay driven by whatever the last timer interrupt wrote.
 * 40 kHz LSI / 32 = 1250 Hz, reload 3000 -> 2.4 s.
 */
#define WITH_WATCHDOG 1
static const uint16_t IWDG_RELOAD = 3000;

#ifdef WITH_WATCHDOG
#include <libmaple/iwdg.h>
#define WDT_FEED() iwdg_feed()
#else
#define WDT_FEED() do { } while (0)
#endif



// see: https://www.compuphase.com/electronics/reflowsolderprofiles.htm  
static const char DEFAULT_PROFILE_NAME[10]      = "SAC305";
static const uint16_t DEFAULT_SOAK_TEPM_A       = 150;
static const uint16_t DEFAULT_SOAK_TEPM_B       = 180;
static const uint16_t DEFAULT_SOAK_DURATION     = 120;
static const uint16_t DEFAULT_PEAK_TEPM         = 245;
static const uint16_t DEFAULT_PEAK_DURATION     = 15;
static const float DEFAULT_RAMP_UP_RATE         = 2.0; // degrees / second (keep it about 1/2 of maximum to prevent PID overshooting)
static const float DEFAULT_RAMP_DOWN_RATE       = 4.0; // degrees / second
static const uint8_t FACTORY_FAN_ASSIST_SPEED   = 33;


/*
Kp: Determines how aggressively the PID reacts to the current amount of error (Proportional) (double >=0)
Ki: Determines how aggressively the PID reacts to error over time (Integral) (double>=0)
Kd: Determines how aggressively the PID reacts to the change in error (Derivative) (double>=0)

Experimental method to tune PID:

> Set all gains to 0.
> Increase Kd until the system oscillates.
> Reduce Kd by a factor of 2-4.
> Set Kp to about 1% of Kd.
> Increase Kp until oscillations start.
> Decrease Kp by a factor of 2-4.
> Set Ki to about 1% of Kp.
> Increase Ki until oscillations start.
> Decrease Ki by a factor of 2-4.

*/
#define PID_SAMPLE_TIME 200
#define FACTORY_KP 4.0 // 1.75 //4.0
#define FACTORY_KI 0.05 // 0.03 // 0.05
#define FACTORY_KD 2.0 //3.0//2.0




/*
 * Oven autotune, see tuner.h.
 *
 * The run holds the element fully on up to the lower working point, then bangs
 * it on and off TUNE_HYST degrees either side of each working point and measures
 * the resulting oscillation.  TUNE_CYCLES measured cycles per point are used
 * (the first one is always discarded), so expect the whole run to take a while:
 * a toaster oven's period is a minute or two, which is why the timeout is
 * generous.  The worst case is bounded by the timeout, not by luck.
 */
static const uint8_t  TUNE_CYCLES           = 3;      // measured relay cycles per working point
static const float    TUNE_HYST             = 4.0;    // degC either side of the working point
static const uint8_t  TUNE_PEAK_MARGIN      = 10;     // degC below the profile peak for the upper point
static const uint8_t  TUNE_HEAT_DUTY        = 100;    // % duty while heating to the first point
static const float    TUNE_RELAY_STEP       = 50.0;   // half of the 0-100 % relay swing
static const uint32_t TUNE_POINT_TIMEOUT_MS = 20UL * 60UL * 1000UL;

/*
 * Acceptance limits.  Outside these the oven did not behave like something a PID
 * can hold, so the old gains and model are kept rather than replaced by noise.
 */
static const float TUNE_MIN_AMP           = 1.5;    // degC peak to peak; below this it is thermocouple noise
static const float TUNE_MIN_PERIOD_S      = 10.0;   // s
static const float TUNE_MIN_SLOPE         = 0.01;   // % duty per degC
static const float TUNE_MIN_DUTY_PER_RATE = 1.0;    // % duty per degC/s
static const float TUNE_MAX_DUTY_PER_RATE = 300.0;  // % duty per degC/s

/*
 * The cooling window at the end of the run.  The ramp gain is derived from how
 * fast the oven sheds heat with the element off, over a window long enough that
 * the thermocouple lag does not dominate it.  Ambient is only used to scale that
 * measurement, so being a few degrees out costs a few percent on the ramp
 * feed-forward and nothing else.
 */
static const uint32_t TUNE_COOL_MS    = 120UL * 1000UL;
static const float    TUNE_MIN_COOL_DROP = 5.0;     // degC it has to shed in that window
static const float    TUNE_AMBIENT       = 25.0;    // degC

/*
 * Gains from the ultimate gain and period (Tyreus-Luyben: Kp = Ku/3.2,
 * Ti = 2.2 Pu, Td = Pu/6.3).  Deliberately slower than Ziegler-Nichols: an oven
 * that overshoots its peak has to wait for the part to cool down again.
 */
static const float TUNE_KP_DIVISOR = 3.2;
static const float TUNE_TI_FACTOR  = 2.2;
static const float TUNE_TD_FACTOR  = 0.159;

static const float TUNE_KP_MIN = 0.05;
static const float TUNE_KP_MAX = 20.0;
static const float TUNE_KI_MIN = 0.0001;
static const float TUNE_KI_MAX = 5.0;
/* Past this the derivative term turns the MAX6675's 0.25 degC resolution into duty jitter. */
static const float TUNE_KD_MAX = 50.0;


#endif // CONFIG_H
