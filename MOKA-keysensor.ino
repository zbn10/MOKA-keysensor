#include <Wire.h>
#include <megaTinyCore.h>
//#include <tinyNeoPixel_Static.h>
#include "src/i2c_control.h"
#include "src/keysensor.h"

#define _STR(x) #x
#define STR(x) _STR(x)

#ifndef MCUNUM
#error "MCUNUM not defined"
#endif

#ifndef RES
#error "RES not defined"
#endif

#ifndef SMOOTH
#error "SMOOTH not defined"
#endif

#ifndef TYPE
#error "TYPE not defined"
#else
#if TYPE == -1
#define STYPE SensorType::DECL
#elif TYPE == 1
#define STYPE SensorType::INCL
#else
#error "TYPE must be either -1 or 1"
#endif
#endif
#pragma message("\n###################################################\nMCU " STR(MCUNUM) ", " STR(STYPE) ", Resolution " STR(RES) ", Smooth " STR(SMOOTH) "\n###################################################\n")

LED led(RGBLED_PIN);
#ifdef DEBUG
CircularBuffer dmsg;
bool isDebugMode = false;
#endif

KeySensor ks[I2CCtrl::NKEYS] = {
  KeySensor(0, PIN_PA4, STYPE, RES),
  KeySensor(1, PIN_PA5, STYPE, RES),
  KeySensor(2, PIN_PA6, STYPE, RES),
  KeySensor(3, PIN_PA7, STYPE, RES),
  KeySensor(4, PIN_PA1, STYPE, RES),
  KeySensor(5, PIN_PA2, STYPE, RES),
  KeySensor(6, PIN_PA3, STYPE, RES),
};

KeySensorManager ksm(ks);
TimeMeasurement mainloop;
unsigned long periodic_ms = 0;
bool periodic_flag = false;



void setup() {
  analogReference(INTERNAL2V048);
  ksm.initSensors();

  ksm.releaseCalibration();
  ksm.readPressCalibration(usersigRawpressRead);
  ksm.validateUpperLowerRange();

#ifdef DEBUG
#ifdef SCONS
  dmsg.setStream(&Serial);
#endif
#endif

  pinMode(RGBLED_PIN, OUTPUT);
  led.setBrightness();
  led.reset2state();
  led.show();

  Wire.onRequest(WireRequestEvent);
  Wire.onReceive(WireReceiveEvent);
#ifdef DUMMYMCU
#pragma message("<<< using DUMMY MCU >>>")
  uint8_t mcuaddr[] = {I2CCtrl::MCU0D_ADDR, I2CCtrl::MCU1D_ADDR, I2CCtrl::MCU2D_ADDR,
    I2CCtrl::MCU3D_ADDR, I2CCtrl::MCU4D_ADDR, I2CCtrl::MCU5D_ADDR};
  Wire.begin(mcuaddr[MCUNUM], true, WIRE_ADDRESS_MASK(I2CCtrl::MCUD_MASK));
#else
  uint8_t mcuaddr[] = {I2CCtrl::MCU0_ADDR, I2CCtrl::MCU1_ADDR, I2CCtrl::MCU2_ADDR,
      I2CCtrl::MCU3_ADDR, I2CCtrl::MCU4_ADDR, I2CCtrl::MCU5_ADDR};
  Wire.begin(mcuaddr[MCUNUM], true);
#endif

  periodic_ms = millis();
}



void loop() {
  unsigned long ms_now = millis();
  if(ms_now - periodic_ms >= PERIODIC_TERM) {
    periodic_ms = ms_now;
    periodic_flag = true;
  } else {
    periodic_flag = false;
  }

  if(ksm.calibration_mode == ksm.CALIBRATION_MODE_ENTER) {
    ksm.calibration(); // measure and collect bottom position os keys for a while.
    return;
  } else if(ksm.calibration_mode == ksm.CALIBRATION_MODE_EXIT) {
    ksm.calibrationSaveResults(usersigRawpressUpdate);
    ksm.calibration_mode = ksm.CALIBRATION_MODE_NONE;
    ksm.validateUpperLowerRange();
  }

  if(ksm.do_press_calibration) {
    ksm.do_press_calibration = false;
    ksm.pressCalibration(usersigRawpressUpdate); // one key one time measurement.
    ksm.validateUpperLowerRange();
  }
  if(ksm.do_release_calibration) {
    ksm.do_release_calibration = false;
    ksm.releaseCalibration();
    ksm.validateUpperLowerRange();
  }
  ksm.readKeyVals(ms_now);
  led.ledUpdate();

  mainloop.measurement();
}

/* each 1000 analogReadEnh() time of Attiny3224, read value
PA2 12    : 16 ms, 1273
PA2 13    : 52 ms, 2617
PA2 13 x2 : 81 ms, 7265
PA2 16    : 2975 ms, 21114
PA2 16 x16: 3309 ms, 5007

loop() 100 times on 12bit analogReadEnh()
Attiny1064 takes 300ms
Attiny3224 takes 70ms

loop() 100 times on 10bit analogReadEnh()
Attiny1064 takes 70ms, but raesha v1 sensitivity is between 300 and 250 not quite 256.
*/
