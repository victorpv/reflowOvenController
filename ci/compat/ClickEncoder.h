// ----------------------------------------------------------------------------
// Compile-only declaration of the ClickEncoder API the sketch uses.
//
// 0xPIT/encoder (the library the upstream project lists as a submodule) is
// AVR-only: ClickEncoder.h includes <avr/io.h> and reads PCINT registers, so it
// cannot be compiled for an STM32 target. This sketch calls a ported version
// that is not published in this repository, which means the CI gate has no real
// header to use.
//
// This file only carries the declarations, so `-fsyntax-only` still type-checks
// every use in UI.h and bluePillReflow.ino (constructor arguments, button enum
// values, service()/getButton()). It is on the include path of ci/syntax-check.sh
// only -- never of a real build -- and it deliberately contains no
// implementation.
//
// Keep the signatures in sync with the port you actually build against.
// ----------------------------------------------------------------------------

#ifndef CLICKENCODER_COMPAT_H
#define CLICKENCODER_COMPAT_H

#include <stdint.h>
#include "Arduino.h"

class ClickEncoder {
public:
    enum Button {
        Open,
        Pressed,
        Released,
        Clicked,
        DoubleClicked,
        Held
    };

    ClickEncoder(uint8_t A, uint8_t B, uint8_t BTN = (uint8_t)-1,
                 uint8_t stepsPerNotch = 1, bool active = HIGH);

    void    service(void);
    int16_t getIncrement(void);
    int16_t getValue(void);             // absolute encoder position, this port only
    Button  getButton(void);
    void    setAccelerationEnabled(bool enabled);  // acceleration toggle, this port only
};

#endif // CLICKENCODER_COMPAT_H
