
#ifndef EEPROM_HELPERS_H
#define EEPROM_HELPERS_H

//#include <avr/eeprom.h>
#include "extEEPROM/extEEPROM.h"
#include "globalDefs.h"

extEEPROM myEEPROM(kbits_4, 1, 16, 0x50);
#define eeprom_write_block(source,offset,count) myEEPROM.write((unsigned long)offset,(byte *)source,(unsigned int)count)
#define eeprom_read_block(dest,offset,count) myEEPROM.read((unsigned long)offset,(byte *)dest,(unsigned int)count)
#define eeprom_is_ready() true


// EEPROM offsets
const uint16_t offsetFanSpeed   = maxProfiles * sizeof(profile_t) + 1; // one byte
const uint16_t offsetProfileNum = maxProfiles * sizeof(profile_t) + 2; // one byte
const uint16_t offsetPidConfig  = maxProfiles * sizeof(profile_t) + 3; // sizeof(PID_t)


bool savePID() {
  do {} while (!(eeprom_is_ready()));
  eeprom_write_block(&heaterPID, offsetPidConfig, sizeof(PID_t));
  return true;
}

bool loadPID() {
  do {} while (!(eeprom_is_ready()));
  eeprom_read_block(&heaterPID, offsetPidConfig, sizeof(PID_t));
  return true;  
}


void saveFanSpeed() {
  myEEPROM.write(offsetFanSpeed, (uint8_t)fanAssistSpeed & 0xff);
  delay(250);
}

void loadFanSpeed() {
  fanAssistSpeed = myEEPROM.read(offsetFanSpeed) & 0xff;
}

void saveLastUsedProfile() {
  myEEPROM.write(offsetProfileNum, (uint8_t)activeProfileId );
}

void loadProfileName(uint8 profile, char *name) {
    uint16_t offset = profile * sizeof(profile_t);
    eeprom_read_block(name, offset, NAME_LENGHT);
}


bool loadParameters(uint8_t profile) {
  uint16_t offset = profile * sizeof(profile_t);

  do {} while (!(eeprom_is_ready()));
  eeprom_read_block(&activeProfile, offset, sizeof(profile_t));

#ifdef WITH_CHECKSUM
  return activeProfile.checksum == crc8((uint8_t *)&activeProfile, sizeof(profile_t) - sizeof(uint8_t));
#else
  return true;  
#endif
}

/*
 * Reject the values a corrupt or hand-edited profile can hold but the stage
 * machine cannot cope with: a zero soakDuration divides by zero when the soak
 * ramp rate is computed, and a zero peakDuration silently skips the peak stage.
 */
void sanitiseProfile() {
  if (activeProfile.soakDuration < 1) activeProfile.soakDuration = 1;
  if (activeProfile.peakDuration < 1) activeProfile.peakDuration = 1;
  if (activeProfile.soakTempA < 0)    activeProfile.soakTempA    = 0;
  if (activeProfile.soakTempB < 0)    activeProfile.soakTempB    = 0;
  if (activeProfile.peakTemp   < 0)   activeProfile.peakTemp     = 0;
  if (activeProfile.rampUpRate   < 0.0f) activeProfile.rampUpRate   = 0.0f;
  if (activeProfile.rampDownRate < 0.0f) activeProfile.rampDownRate = 0.0f;
}

/*
 * Load a profile and make sure it is usable.
 *
 * loadParameters() returns false when the stored checksum does not match, which
 * is what a blank or half-written slot looks like.  That result used to be
 * discarded and the junk used as-is.  On a mismatch the built-in profile for that
 * slot is substituted in RAM only, leaving the EEPROM copy alone so that a
 * transient I2C error cannot destroy a good profile.
 */
bool loadProfileChecked(uint8_t profile) {
  bool ok = loadParameters(profile);
  if (!ok) {
    const uint8_t n = sizeof(romProfiles) / sizeof(romProfiles[0]);
    activeProfile = romProfiles[profile % n];
  }
  sanitiseProfile();
  return ok;
}

void loadLastUsedProfile() {
  activeProfileId = (myEEPROM.read(offsetProfileNum) & 0xff);
  if (activeProfileId > maxProfiles) activeProfileId = maxProfiles;
  profileLoadFailed = !loadProfileChecked(activeProfileId);
}

bool saveParameters(uint8_t profile) {
#ifndef PIDTUNE
  uint16_t offset = profile * sizeof(profile_t);

#ifdef WITH_CHECKSUM
  activeProfile.checksum = crc8((uint8_t *)&activeProfile, sizeof(profile_t) - sizeof(uint8_t));
#endif

  do {} while (!(eeprom_is_ready()));
  eeprom_write_block(&activeProfile, offset, sizeof(profile_t));
#endif
  return true;
}

#endif //EEPROM_HELPERS_H
