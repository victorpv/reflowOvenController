// ----------------------------------------------------------------------------
// Compile-only declaration of the PID API this sketch uses.
//
// The sketch was written against a locally modified copy of br3ttb's
// Arduino-PID-Library: it links the PID to *float* variables
// (PID PID_1(&Input, &Output, &Setpoint, ...)), while the published library
// takes double*. That copy is not in this repository, so the CI gate has no
// real header that matches these call sites.
//
// This file only carries the declarations, so `-fsyntax-only` still type-checks
// every PID call in bluePillReflow.ino. It is on the include path of
// ci/syntax-check.sh only -- never of a real build -- and it deliberately
// contains no implementation. Once the real library is vendored into the repo,
// drop this file (and -I ci/compat) and the gate will use it instead.
// ----------------------------------------------------------------------------

#ifndef PID_V1_COMPAT_H
#define PID_V1_COMPAT_H

#define LIBRARY_VERSION "1.1.1-compat"
#define LIBRARY_NUMBER  (1)

#define AUTOMATIC 1
#define MANUAL    0
#define DIRECT    0
#define REVERSE   1

class PID {
public:
    PID(float *Input, float *Output, float *Setpoint,
        float Kp, float Ki, float Kd, int ControllerDirection);

    void SetMode(int Mode);
    void SetOutputLimits(float Min, float Max);
    void SetTunings(float Kp, float Ki, float Kd);
    void SetControllerDirection(int Direction);
    void SetSampleTime(int NewSampleTime);

    bool Compute(void);
};

#endif // PID_V1_COMPAT_H
