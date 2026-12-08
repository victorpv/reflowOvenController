#ifndef UI_H
#define UI_H

#include <Adafruit_GFX.h>
//#include <PDQ_GFX.h>        // PDQ: Core graphics library
#include <SPI.h>
#include "TFT_ILI9163C/TFT_ILI9163C.h"
//#include "PDQ_ST7735_config.h"      // PDQ: ST7735 pins and other setup for this sketch
//#include <PDQ_ST7735.h>     // PDQ: Hardware-specific driver library
//#define ST7735_RST_PIN 8
#include <Menu.h>
#include <ClickEncoder.h>
#include "globalDefs.h"
#include "eepromHelpers.h"
#include "config.h"

#define MENU_TEXT_XPOS 5
#define MENU_BAR_XPOS 3


// ----------------------------------------------------------------------------
// Hardware Configuration 

// 1.44" or 1.8" TFT via SPI -> breadboard

#define TEMPERATURE_WINDOW 1.2 // n times the profile's maximum temperature


// ----------------------------------------------------------------------------
SPIClass tftSPI(2);

TFT_ILI9163C tft = TFT_ILI9163C(PIN_LCD_CS, PIN_LCD_DC, PIN_LCD_RST);    // PDQ: create LCD object (using pins in "PDQ_ST7735_config.h")


// ------------ menu

Menu::Engine MenuEngine;

const uint8_t menuItemHeight = 12;
const uint8_t menuItemsVisible = 10;
bool menuUpdateRequest = true;
bool initialProcessDisplay = false;

// track menu item state to improve render preformance
typedef struct {
  const Menu::Item_t *mi;
  uint8_t pos;
  bool current;
} LastItemState_t;

LastItemState_t currentlyRenderedItems[menuItemsVisible];

// ------------ encoder
ClickEncoder Encoder(PIN_ENC_A, PIN_ENC_B, PIN_ENC_BTN, ENC_STEPS_PER_NOTCH, IS_ENC_ACTIVE);
int16_t encMovement;
int16_t encAbsolute;
int16_t encLastAbsolute = 0;

// ------------ 

float pxPerSec;
float pxPerC;
uint16_t xOffset; // used for wraparound on x axis


void setupTFT() {

/*
    FastPin<ST7735_RST_PIN>::setOutput();
  FastPin<ST7735_RST_PIN>::hi();
  FastPin<ST7735_RST_PIN>::lo();
  delay(1);
  FastPin<ST7735_RST_PIN>::hi();
*/
  tft.begin(&tftSPI);
  tft.setTextWrap(false);
  tft.setTextSize(1);
  tft.setRotation(LCD_ROTATION);
  tft.fillScreen(WHITE);
  tft.setTextColor(BLACK, WHITE);
}

void   setupMenu() {
/*    menuExit(Menu::actionDisplay); // reset to initial state
  MenuEngine.navigate(&miCycleStart);
  currentState = Settings;
  menuUpdateRequest = true;*/
}

void displaySplash() {
      tft.fillScreen(WHITE);

  tft.setTextColor(BLACK);
  // splash screen
  tft.setCursor(2, 30);
  tft.setTextSize(2);
  tft.print("STM32flow");
  tft.setCursor(2, 48);
  tft.print("Controller");
  tft.setTextSize(1);
  tft.setCursor(52, 67);
  tft.print("v"); tft.print(ver);

  tft.setCursor(0, 99);
  tft.print("(c)2014 0xPIT");
  tft.setCursor(0, 109);
  tft.print("(c)2017 Dasaki");
  tft.setCursor(0, 119);
  tft.print("(c)2017 Victor Perez");
  delay(3000);
}


void displayError(int error) {

  tft.setTextSize(1);
  tft.setTextColor(WHITE, RED);
  tft.fillScreen(RED);

  tft.setCursor(10, 10);

  if (error < 9) {
    tft.println("Thermocouple Error");
    tft.setCursor(10, 30);
    switch (error) {
      case 0b001:
        tft.println("Open Circuit");
        break;
      case 0b010:
        tft.println("GND Short");
        break;
      case 0b100:
        tft.println("VCC Short");
        break;
    }
    tft.setCursor(10, 60);
    tft.println("Power off,");
    tft.setCursor(10, 75);
    tft.println("check connections");
  }
  else if (error == ERROR_ZX_LOST) {
    tft.println("Mains Sync Lost");
    tft.setCursor(10, 30);
    tft.println("No zero crossings");
    tft.setCursor(10, 45);
    tft.println("detected. Heater is");
    tft.setCursor(10, 60);
    tft.println("off. Check mains and");
    tft.setCursor(10, 75);
    tft.println("the ZX detector.");
  }
  else if (error == ERROR_OVERTEMP) {
    tft.println("Over Temperature");
    tft.setCursor(10, 30);
    tft.println("Oven went above the");
    tft.setCursor(10, 45);
    tft.println("profile peak. Heater");
    tft.setCursor(10, 60);
    tft.println("is off. Check the SSR");
    tft.setCursor(10, 75);
    tft.println("and the profile.");
  }
  else {
    tft.println("Temperature");
    tft.setCursor(10, 30);
    tft.println("following error");
    tft.setCursor(10, 45);
    tft.print("during ");
    tft.println((error == 10) ? "heating" : "cooling");
  }
  #ifdef WITH_BEEPER
    tone(PIN_BEEPER,BEEP_FREQ,2000);  //Error Beep
  #endif
  while (1) { //  stop, but keep the watchdog fed so the message stays up
    WDT_FEED();
  }
}

// ----------------------------------------------------------------------------

void alignRightPrefix(uint16_t v) {
  if (v < 1e2) tft.print(' ');
  if (v < 1e1) tft.print(' ');
}
// ----------------------------------------------------------------------------

void displayThermocoupleData(uint8_t xpos, uint8_t ypos) {
  tft.setCursor(xpos, ypos);
  tft.setTextColor(BLACK, WHITE);

  // temperature
  tft.setTextSize(2);
  alignRightPrefix((int)temperature);
  switch (tcStat) {
    case 0:
      tft.print((uint8_t)temperature);
      tft.print("\367C");
      break;
    case 1:
      tft.print("---");
      break;
  }
}


// ----------------------------------------------------------------------------


void clearLastMenuItemRenderState() {
  // memset(&currentlyRenderedItems, 0xff, sizeof(LastItemState_t) * menuItemsVisible);
  for (uint8_t i = 0; i < menuItemsVisible; i++) {
    currentlyRenderedItems[i].mi = NULL;
    currentlyRenderedItems[i].pos = 0xff;
    currentlyRenderedItems[i].current = false;
  }
}

// ----------------------------------------------------------------------------

extern const Menu::Item_t miRampUpRate, miRampDnRate, miSoakTime, 
                          miSoakTempA, miSoakTempB, miPeakTime, miPeakTemp,
                          miLoadProfile, miSaveProfile,
                          miPidSettingP, miPidSettingI, miPidSettingD,
                          miFanSettings, miFactoryReset;


// ----------------------------------------------------------------------------

bool menuExit(const Menu::Action_t a) {
  clearLastMenuItemRenderState();
  MenuEngine.lastInvokedItem = &Menu::NullItem;
  menuUpdateRequest = true;
  return false;
}

// ----------------------------------------------------------------------------

bool menuDummy(const Menu::Action_t a) {
  return true;
}

// ----------------------------------------------------------------------------

void printFloat(float val, uint8_t precision = 1) {
  ftoa(buf, val, precision);
  tft.print(buf);
}


// ----------------------------------------------------------------------------

void getItemValuePointer(const Menu::Item_t *mi, float **d, int16_t **i) {
  if (mi == &miRampUpRate)  *d = &activeProfile.rampUpRate;
  if (mi == &miRampDnRate)  *d = &activeProfile.rampDownRate;
  if (mi == &miSoakTime)    *i = &activeProfile.soakDuration;
  if (mi == &miSoakTempA)    *i = &activeProfile.soakTempA;
  if (mi == &miSoakTempB)    *i = &activeProfile.soakTempB;
  if (mi == &miPeakTime)    *i = &activeProfile.peakDuration;
  if (mi == &miPeakTemp)    *i = &activeProfile.peakTemp;
  if (mi == &miPidSettingP) *d = &heaterPID.Kp;
  if (mi == &miPidSettingI) *d = &heaterPID.Ki;
  if (mi == &miPidSettingD) *d = &heaterPID.Kd;
  if (mi == &miFanSettings) *i = &fanAssistSpeed;
}

// ----------------------------------------------------------------------------

bool isPidSetting(const Menu::Item_t *mi) {
  return mi == &miPidSettingP || mi == &miPidSettingI || mi == &miPidSettingD;
}

bool isRampSetting(const Menu::Item_t *mi) {
  return mi == &miRampUpRate || mi == &miRampDnRate;
}

// ----------------------------------------------------------------------------

bool getItemValueLabel(const Menu::Item_t *mi, char *label) {
  int16_t *iValue = NULL;
  float  *dValue = NULL;
  char *p;

  getItemValuePointer(mi, &dValue, &iValue);

  if (isRampSetting(mi) || isPidSetting(mi)) {
    p = label;
    ftoa(p, *dValue, (isPidSetting(mi)) ? 2 : 1); // need greater precision with pid values
    p = label;

    if (isRampSetting(mi)) {
      while(*p != '\0') p++;
      *p++ = 0xf7; *p++ = 'C'; *p++ = '/'; *p++ = 's';
      *p = '\0';
    }
  }
  else {
    if (mi == &miPeakTemp || mi == &miSoakTempA || mi == &miSoakTempB ) {
      itostr(label, *iValue, "\367C");
    }
    if (mi == &miPeakTime || mi == &miSoakTime) {
      itostr(label, *iValue, "s");
    }
    if (mi == &miFanSettings) {
      itostr(label, *iValue, "%");
    }
  }

  return dValue || iValue;
}

// ----------------------------------------------------------------------------

bool menu_editNumericalValue(const Menu::Action_t action) { 
  if (action == Menu::actionDisplay) {
    bool initial = currentState != Edit;
    currentState = Edit;
    uint8_t y;

    tft.setTextSize(1);
    if (initial) {
      tft.setTextColor(BLACK, WHITE);
      tft.setCursor(MENU_TEXT_XPOS, 85);
      tft.print("Edit & click to save.");
      Encoder.setAccelerationEnabled(true);
    }

    for (uint8_t i = 0; i < menuItemsVisible; i++) {
      if (currentlyRenderedItems[i].mi == MenuEngine.currentItem) {
        y = currentlyRenderedItems[i].pos * menuItemHeight + 2;

        /*
         * Removed this check to overfill the space before rewriting. Could also print
         * a space after the value,need to test.
         */
        if (initial) {
          tft.fillRect(69+MENU_TEXT_XPOS, y - 1, tft.width()-69-MENU_TEXT_XPOS-2, menuItemHeight - 2, RED);
        }

        tft.setCursor(70+MENU_TEXT_XPOS, y);
        break;
      }
    }

    tft.setTextColor(WHITE, RED);

    int16_t *iValue = NULL;
    float  *dValue = NULL;
    getItemValuePointer(MenuEngine.currentItem, &dValue, &iValue);

    if (isRampSetting(MenuEngine.currentItem) || isPidSetting(MenuEngine.currentItem)) {
      float tmp;
      float factor = (isPidSetting(MenuEngine.currentItem)) ? 100 : 10;

      if (initial) {
        tmp = *dValue;
        tmp *= factor;
        encAbsolute = (int16_t)tmp;
        encLastAbsolute = encAbsolute - 1;
      }
      else {
        tmp = encAbsolute;
        tmp /= factor;
        *dValue = tmp;
      }
      /*
       * Clamp Temp values to positive numbers
       */
      if (isRampSetting(MenuEngine.currentItem)){
          *dValue = max(*dValue, +0.0f);
          encAbsolute = max(encAbsolute, (int16_t)0);
      }
    }
    else {
      if (initial) {
          encAbsolute = *iValue;
          encLastAbsolute = encAbsolute +1;
      }
      else {
          if (MenuEngine.currentItem == &miFanSettings) {
              encAbsolute = constrain(encAbsolute,0,100);
          }
          else if (MenuEngine.currentItem == &miSoakTime || MenuEngine.currentItem == &miPeakTime) {
              /*
               * Durations must stay at 1 second or more: soakDuration is a divisor
               * when the soak ramp rate is computed, and a zero peak time skips the
               * peak stage entirely.
               */
              encAbsolute = constrain(encAbsolute,1,280);
          }
          else {
              encAbsolute = constrain(encAbsolute,0,280);
          }
          *iValue = encAbsolute;
      }
    }
    if (encAbsolute != encLastAbsolute) {
      getItemValueLabel(MenuEngine.currentItem, buf);
      tft.fillRect(69+MENU_TEXT_XPOS, y - 1, tft.width()-69-MENU_TEXT_XPOS-2, menuItemHeight - 2, RED);
      tft.print(buf);
      tft.setTextColor(BLACK, WHITE);
      encLastAbsolute = encAbsolute;
    }
  }

  if (action == Menu::actionParent || action == Menu::actionTrigger) {
    clearLastMenuItemRenderState();
    menuUpdateRequest = true;
    MenuEngine.lastInvokedItem = &Menu::NullItem;


    if (currentState == Edit) { // leave edit mode, return to menu
      if (isPidSetting(MenuEngine.currentItem)) {
        savePID();
      }
      else if (MenuEngine.currentItem == &miFanSettings) {
        saveFanSpeed();
      }
      // don't autosave profile, so that one can do "save as" without overwriting the current profile

      currentState = Settings;
      Encoder.setAccelerationEnabled(false);
      return false;
    }

    return true;
  }
}


// ----------------------------------------------------------------------------

// Defined in tuner.h, which is included after this file because it needs the
// loop's Input.  Factory reset has to drop the measured oven model as well, so
// the call is made through this declaration.
void clearOvenModel(void);

// Also in tuner.h: the read-only page that shows what the autotune measured.
void showOvenModelPage(void);

void factoryReset() {
  //makeDefaultProfile();

  tft.fillScreen(BLUE);
  tft.setTextColor(YELLOW);
  tft.setTextSize(1);
  tft.setCursor(10, 50);
  tft.print("Resetting...");

  // then save factory profiles settings to corresponding slots
  for (uint8_t i = 0; i < (sizeof( romProfiles ) / sizeof( romProfiles[0])); i++) {
      strcpy (activeProfile.name,  romProfiles[i].name);
      activeProfile.rampUpRate      = romProfiles[i].rampUpRate;
      activeProfile.rampDownRate    = romProfiles[i].rampDownRate;
      activeProfile.soakTempA       = romProfiles[i].soakTempA;
      activeProfile.soakTempB       = romProfiles[i].soakTempB;
      activeProfile.soakDuration    = romProfiles[i].soakDuration;
      activeProfile.peakTemp        = romProfiles[i].peakTemp;
      activeProfile.peakDuration    = romProfiles[i].peakDuration;
    saveParameters(i);
  }

  fanAssistSpeed = FACTORY_FAN_ASSIST_SPEED;
  saveFanSpeed();

  heaterPID.Kp =  FACTORY_KP;// 0.60;
  heaterPID.Ki =  FACTORY_KI; //0.01;
  heaterPID.Kd = FACTORY_KD; //19.70;
  savePID();

  // the measured oven model goes too, so a reset really is stock behaviour
  clearOvenModel();

  activeProfileId = 0;
  saveLastUsedProfile();

  delay(500);
}

// ----------------------------------------------------------------------------

bool menu_factoryReset(const Menu::Action_t action) {
  if (action == Menu::actionDisplay) {
    bool initial = currentState != Edit;
    currentState = Edit;

    if (initial) { // TODO: add eyecandy: colors or icons
      tft.setTextColor(BLACK, WHITE);
      tft.setTextSize(1);
      tft.setCursor(10, tft.height()-38);
      tft.print("Click to confirm");
      tft.setCursor(10, tft.height()-28);
      tft.print("Doubleclick to exit");
    }
  }

  if (action == Menu::actionTrigger) { // do it
    factoryReset();
    tft.fillScreen(WHITE);
    MenuEngine.navigate(MenuEngine.getParent());
    return false;
  }

  if (action == Menu::actionParent) {
    if (currentState == Edit) { // leave edit mode only, returning to menu
      tft.fillRect(10, tft.height()-38, tft.width(), 20, WHITE);
      //  tft.fillScreen(WHITE);
      currentState = Settings;
      clearLastMenuItemRenderState();
      return false;
    }
  }
}


// ----------------------------------------------------------------------------

/*
 * Autotune entry.  Like factory reset it asks for a click first: the run heats
 * the oven to two working points and takes several minutes.
 */
bool menu_autotune(const Menu::Action_t action) {
  if (action == Menu::actionDisplay) {
    bool initial = currentState != Edit;
    currentState = Edit;

    if (initial) {
      tft.setTextColor(BLACK, WHITE);
      tft.setTextSize(1);
      tft.setCursor(10, tft.height()-38);
      tft.print("Click to autotune");
      tft.setCursor(10, tft.height()-28);
      tft.print("Doubleclick to exit");
    }
  }

  if (action == Menu::actionTrigger) {
    /*
     * Hand over to loop(): it starts the run on its next pass, drives the element
     * and puts the PID back when the run ends.
     */
    menuExit(action);
    ovenTuneRequest = true;
    currentState = Tune;
    initialProcessDisplay = false;
    menuUpdateRequest = false;
    return false;
  }

  if (action == Menu::actionParent) {
    if (currentState == Edit) {
      tft.fillRect(10, tft.height()-38, tft.width(), 20, WHITE);
      currentState = Settings;
      clearLastMenuItemRenderState();
      return false;
    }
  }

  return false;
}

// ----------------------------------------------------------------------------

/*
 * Read-only: the stored oven model.  Menu::invoke() sends actionDisplay on the
 * first click on an item and actionTrigger on the next one, so both open the
 * page here: every click shows it.  The page itself returns on the next click,
 * and the list is redrawn behind it.
 */
bool menu_ovenModel(const Menu::Action_t action) {
  if (action == Menu::actionDisplay || action == Menu::actionTrigger) {
    showOvenModelPage();
    clearLastMenuItemRenderState();
    menuUpdateRequest = true;
  }

  return false;
}

void memoryFeedbackScreen(uint8_t profileId, bool loading) {
  tft.fillScreen(GREEN);
  tft.setTextSize(1);
  tft.setTextColor(BLACK);
  tft.setCursor(10, 50);
  tft.print(loading ? "Loading" : "Saving");
  tft.print(" profile ");
  tft.print(profileId);
}

// ----------------------------------------------------------------------------

void saveProfile(unsigned int targetProfile, bool quiet = false);

void loadProfile(unsigned int targetProfile) {
  memoryFeedbackScreen(targetProfile, true);
  bool ok = loadParameters(targetProfile);
  sanitiseProfile();   // never let a bad slot reach the stage machine

  if (!ok) {
    tft.fillScreen(GREEN);
    tft.setTextSize(1);
    tft.setTextColor(BLACK);
    uint8_t checksum = crc8((uint8_t *)&activeProfile, sizeof(profile_t) - sizeof(uint8_t));
    tft.setCursor(20,20);
    tft.print(checksum);
    tft.print(", saved: ");
    tft.print(activeProfile.checksum);

    tft.setCursor((tft.width()/2)-40, (tft.height()/2)-10);
    tft.print("Checksum error!");
    tft.setCursor((tft.width()/2)-40, (tft.height()/2));
    tft.print("Review profile.");
    delay(2500);
  }


  // save in any way, as we have no undo
  activeProfileId = targetProfile;
  /*
   * This just updates what the lastest profile that was loaded in eeprom
   *
   */
  saveLastUsedProfile();

  delay(500);
}


// ----------------------------------------------------------------------------

bool menu_saveLoadProfile(const Menu::Action_t action) {
  bool isLoad = MenuEngine.currentItem == &miLoadProfile;

  if (action == Menu::actionDisplay) {
    bool initial = currentState != Edit;
    currentState = Edit;

    tft.setTextColor(BLACK, WHITE);
    tft.setTextSize(1);

    if (initial) {
      tft.fillScreen(WHITE);
      encAbsolute = activeProfileId;
      encLastAbsolute = encAbsolute-1;
      //tft.setCursor(10, 90);
      tft.setCursor(10, tft.height()-28);
      tft.print("Doubleclick to exit");
    }

    encAbsolute = constrain(encAbsolute, 0, maxProfiles);

    //tft.setCursor(10, 80);
    if (encAbsolute != encLastAbsolute) {
        encLastAbsolute = encAbsolute;
        tft.setCursor(10, 18);
        tft.print("Click to ");
        tft.print((isLoad) ? "load " : "save ");
        tft.setTextColor(WHITE, RED);
        if (encAbsolute<10){
            tft.print(" ");
        }
        tft.print(encAbsolute);

        loadProfileName(encAbsolute, buf);
        tft.fillRect(9, 27, (NAME_LENGHT * 6 + 1), menuItemHeight, BLUE);
        tft.setCursor(10, 29);
        tft.setTextColor(WHITE, BLUE);
        tft.print(buf);
    }
  }

  if (action == Menu::actionTrigger) {
    (isLoad) ? loadProfile(encAbsolute) : saveProfile(encAbsolute);
    tft.fillScreen(WHITE);
    MenuEngine.navigate(MenuEngine.getParent());
    return false;
  }

  if (action == Menu::actionParent) {
    if (currentState == Edit) { // leave edit mode only, returning to menu
      tft.fillRect(10, tft.height()-38, tft.width(), 20, WHITE);
      currentState = Settings;
      clearLastMenuItemRenderState();
      return false;
    }
  }
}

// ----------------------------------------------------------------------------

bool menu_cycleStart(const Menu::Action_t action) {
  if (action == Menu::actionDisplay) {
    startCycleZeroCrossTicks = zeroCrossTicks;
    menuExit(action);

    currentState = RampToSoak;
    initialProcessDisplay = false;
    menuUpdateRequest = false;
  }

  return true;
}

// ----------------------------------------------------------------------------

void renderMenuItem(const Menu::Item_t *mi, uint8_t pos) {
  //ScopedTimer tm("  render menuitem");
  bool isCurrent = MenuEngine.currentItem == mi;
  uint8_t y = pos * menuItemHeight + 2;

  if (currentlyRenderedItems[pos].mi == mi
      && currentlyRenderedItems[pos].pos == pos
      && currentlyRenderedItems[pos].current == isCurrent)
  {
    return; // don't render the same item in the same state twice
  }

  tft.setCursor(MENU_TEXT_XPOS, y);
  tft.setTextSize(1);

  // menu cursor bar
  tft.fillRect(MENU_BAR_XPOS, y - 2, tft.width() - 5, menuItemHeight, isCurrent ? BLUE : WHITE);
  if (isCurrent) tft.setTextColor(WHITE, BLUE);
  else tft.setTextColor(BLACK, WHITE);

  tft.print(MenuEngine.getLabel(mi));

  // show values if in-place editable items
  if (getItemValueLabel(mi, buf)) {
    tft.setCursor(70+MENU_TEXT_XPOS, y);
    tft.print(buf);
    // tft.print("   ");
  }

  // mark items that have children
  if (MenuEngine.getChild(mi) != &Menu::NullItem) {
    tft.print(" \x10  "); // 0x10 -> filled right arrow
  }

  currentlyRenderedItems[pos].mi = mi;
  currentlyRenderedItems[pos].pos = pos;
  currentlyRenderedItems[pos].current = isCurrent;
}

// ----------------------------------------------------------------------------
// Name, Label, Next, Previous, Parent, Child, Callback

MenuItem(miExit, "Menu", Menu::NullItem, Menu::NullItem, Menu::NullItem, miCycleStart, menuExit);

MenuItem(miCycleStart,  "Start Cycle",  miEditProfile, Menu::NullItem, miExit, Menu::NullItem, menu_cycleStart);
MenuItem(miEditProfile, "Edit Profile", miLoadProfile, miCycleStart,   miExit, miRampUpRate, menuDummy);
  MenuItem(miRampUpRate, "Ramp up  ",   miSoakTempA,      Menu::NullItem, miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miSoakTempA,   "Soak temp A", miSoakTempB,      miRampUpRate,   miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miSoakTempB,   "Soak temp B", miSoakTime,      miSoakTempA,   miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miSoakTime,   "Soak time", miPeakTemp,      miSoakTempB,     miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miPeakTemp,   "Peak temp", miPeakTime,      miSoakTime,     miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miPeakTime,   "Peak time", miRampDnRate,    miPeakTemp,     miEditProfile, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miRampDnRate, "Ramp down", Menu::NullItem,  miPeakTime,     miEditProfile, Menu::NullItem, menu_editNumericalValue);
MenuItem(miLoadProfile,  "Load Profile",  miSaveProfile,  miEditProfile, miExit, Menu::NullItem, menu_saveLoadProfile);
MenuItem(miSaveProfile,  "Save Profile",  miFanSettings,  miLoadProfile, miExit, Menu::NullItem, menu_saveLoadProfile);
MenuItem(miFanSettings,  "Fan Speed",  miPidSettings,  miSaveProfile, miExit, Menu::NullItem, menu_editNumericalValue);
MenuItem(miPidSettings,  "PID Settings",  miAutotune, miFanSettings, miExit, miPidSettingP,  menuDummy);
  MenuItem(miPidSettingP,  "Heater Kp",  miPidSettingI, Menu::NullItem, miPidSettings, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miPidSettingI,  "Heater Ki",  miPidSettingD, miPidSettingP,  miPidSettings, Menu::NullItem, menu_editNumericalValue);
  MenuItem(miPidSettingD,  "Heater Kd",  Menu::NullItem, miPidSettingI, miPidSettings, Menu::NullItem, menu_editNumericalValue);
MenuItem(miAutotune,    "Autotune Oven",  miOvenModel,   miPidSettings, miExit, Menu::NullItem, menu_autotune);
MenuItem(miOvenModel,   "Oven Model",  miFactoryReset, miAutotune, miExit, Menu::NullItem, menu_ovenModel);
MenuItem(miFactoryReset, "Factory Reset", Menu::NullItem, miOvenModel, miExit, Menu::NullItem, menu_factoryReset);

// ----------------------------------------------------------------------------
void drawInitialProcessDisplay()
{
  const uint8_t h =  tft.height()-42;
  const uint8_t w = tft.width()-24;
  const uint8_t yOffset =  30; // space not available for graph
  float tmp;
  initialProcessDisplay = true;

    tft.fillScreen(WHITE);
    tft.fillRect(0, 0, tft.width(), menuItemHeight, BLUE);
    tft.setCursor(1, 2);
    /*
     * TODO: print profile name
     */
    if (currentState == Tune) {
      tft.print("Autotune");
    }
    else {
      tft.print("Profile ");
      tft.print(activeProfileId);
    }

    tmp = h / (activeProfile.peakTemp * TEMPERATURE_WINDOW) * 100.0;
    pxPerC = tmp;

    float estimatedTotalTime = 0;//60 * 12;
    // estimate total run time for current profile
    estimatedTotalTime = activeProfile.soakDuration + activeProfile.peakDuration;
    estimatedTotalTime += (activeProfile.peakTemp - temperature)/(float)activeProfile.rampUpRate;
    estimatedTotalTime += (activeProfile.peakTemp - temperature)/(float)activeProfile.rampDownRate;
    estimatedTotalTime *= 1.2; // add some spare

    tmp = w / estimatedTotalTime ; 
    pxPerSec = (float)tmp;

#ifdef SERIAL_VERBOSE
 Serial.print("estimatedTotalTime: ");
    Serial.println(estimatedTotalTime);
    Serial.print("pxPerSec: ");
    Serial.println(pxPerSec);
    Serial.print("Calc pxPerC/S: ");
    Serial.println(pxPerC);
    Serial.print("/");
    Serial.println(pxPerSec);
#endif   
    // 50°C grid
    int16_t t = (uint16_t)(activeProfile.peakTemp * TEMPERATURE_WINDOW);
    tft.setTextColor(tft.Color565(0xa0, 0xa0, 0xa0));
    tft.setTextSize(1);
    for (uint16_t tg = 0; tg < t; tg += 50) {
      uint16_t l = h - (tg * pxPerC / 100) + yOffset;
      tft.drawFastHLine(0, l, tft.width(), tft.Color565(0xe0, 0xe0, 0xe0));
      tft.setCursor(tft.width()-24, l-7);
      alignRightPrefix((int)tg);
      tft.print((int)tg);
      tft.print("\367");
    }
}
// ----------------------------------------------------------------------------
void updateProcessDisplay() {
  const uint8_t h =  tft.height()-42;
  const uint8_t w = tft.width()-24;
  const uint8_t yOffset =  30; // space not available for graph

  uint16_t dx, dy;
  uint8_t y = 2;
  //float tmp;

  // header & initial view
  tft.setTextColor(WHITE, BLUE);
  tft.setTextSize(1);

  if (!initialProcessDisplay) {
    drawInitialProcessDisplay();
  }

  // elapsed time
  uint16_t elapsed = (zeroCrossTicks - startCycleZeroCrossTicks) / (float)(TICKS_PER_SEC);
  tft.setCursor(tft.width()-35, y);
  alignRightPrefix(elapsed);
  tft.print(elapsed);
  tft.print("s");

  y += menuItemHeight + 2;


  displayThermocoupleData(1, y);

  tft.setTextSize(1);

  // current state
  y -= 2;
  tft.setCursor(tft.width()-65, y);
  tft.setTextColor(BLACK, GREEN);

  switch (currentState) {
    #define casePrintState(state) case state: tft.print(#state); break;
    casePrintState(RampToSoak);
    casePrintState(Soak);
    casePrintState(RampUp);
    casePrintState(Peak);
    casePrintState(RampDown);
    casePrintState(CoolDown);
    casePrintState(Complete);
    case Tune: tft.print("Tuning"); break;
    default: tft.print((uint8_t)currentState); break;
  }
  tft.print("        "); // lazy: fill up space

  tft.setTextColor(BLACK, WHITE);

  // set point
  y += 10;
  tft.setCursor(tft.width()-65, y);
  tft.print("Sp:");
  alignRightPrefix((int)Setpoint);
  printFloat(Setpoint);
  tft.print("\367C  ");

  // draw temperature curves

  if (xOffset >= elapsed) {
    xOffset = 0;
  }

  do { // x with wrap around

    dx = (uint16_t)((elapsed - xOffset) * pxPerSec);
    if (dx > w) {
      xOffset = elapsed;
    }
  } while(dx > w);

  // temperature setpoint
  dy = h - ((uint16_t)Setpoint * pxPerC / 100) + yOffset;
  tft.drawPixel(dx, dy, BLUE);

  // actual temperature
  dy = h - ((uint16_t)temperature * pxPerC / 100) + yOffset;
  tft.drawPixel(dx, dy, RED);

  // bottom line
  y = 119;

  // set values
  tft.setCursor(1, y);
  tft.print("\xef");
  alignRightPrefix((int)heaterValue);
  tft.print((int)heaterValue);
  tft.print('%');

  tft.print(" \x2a");
  alignRightPrefix((int)fanValue);
  tft.print((int)fanValue);
  tft.print('%');

  /*
   * Once the cycle is done the ramp rate is meaningless: show how far the run
   * strayed from the profile instead, which is what a tuning change is judged by.
   */
  if (currentState == Complete) {
    tft.print(" err ");
    printFloat(trackErrorMax);
    tft.print("\367C  ");
  }
  else {
    tft.print(" \x12 "); // alternative: \x7f
    printFloat(rampRate);
    tft.print("\367C/s    ");
  }

}
// ----------------------------------------------------------------------------


#endif // UI_H
