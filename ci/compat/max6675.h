// ----------------------------------------------------------------------------
// Compile-only declaration of the MAX6675 API this sketch uses.
//
// The sketch's temperature.h/bluePillReflow.ino call a default-constructed
// thermocouple plus a begin(cs, ...) call:
//
//     MAX6675 thermocouple;
//     thermocouple.begin(PIN_TC_CS, 0);
//     float reading = thermocouple.readCelsius();
//
// Adafruit's MAX6675-library (the one listed in the upstream project's
// .gitmodules) has neither a default constructor nor begin(): it takes the
// three pins in the constructor and configures them itself. The modified copy
// this fork was built against is not in this repository, so the CI gate has no
// real header that matches these call sites.
//
// This file only carries the declarations, so `-fsyntax-only` still type-checks
// the thermocouple calls. It is on the include path of ci/syntax-check.sh only
// -- never of a real build -- and it deliberately contains no implementation.
// Once the real library is vendored into the repo, drop this file (and
// -I ci/compat) and the gate will use it instead.
// ----------------------------------------------------------------------------

#ifndef MAX6675_COMPAT_H
#define MAX6675_COMPAT_H

#include <stdint.h>
#include "Arduino.h"

class MAX6675 {
public:
    MAX6675();

    void  begin(uint8_t csPin, uint8_t dummies);
    float readCelsius(void);
    float readFahrenheit(void);
};

#endif // MAX6675_COMPAT_H
