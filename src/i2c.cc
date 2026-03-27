#include <Arduino.h>
#include <Wire.h>
#include "keysensor.h"
#include "i2c_control.h"


uint8_t i2c_ctrl = I2CCtrl::GET_VAL;

extern KeySensorManager ksm;
extern LED led;
extern TimeMeasurement mainloop;
extern bool periodic_flag;
#ifdef DEBUG
extern CircularBuffer dmsg;
extern bool isDebugMode;
#endif

int evalI2CCtrl(byte *av) {
  int r = 0;

  /*
  if(c != I2CCtrl::GET_VAL && c != I2CCtrl::GET_MSG) {
    dmsg.print("evalI2CCtrl :");
    dmsg.print(c);
    dmsg.print(", argv:");
    for(int i = 0; i < 10; i++) {
      dmsg.print((int)av[i]);
      dmsg.print(',');
    }
    dmsg.print('\n');
  }
  */

  switch(i2c_ctrl) {
    case I2CCtrl::GET_VAL:
    case I2CCtrl::GET_RAWVAL:
    case I2CCtrl::GET_RAWRELEASE:
    case I2CCtrl::GET_RAWPRESS:
    case I2CCtrl::GET_SEVERAL_DATA:
    case I2CCtrl::GET_LOOPMEASURE:
    case I2CCtrl::GET_MSG:
    case I2CCtrl::GET_VERSION:
      r = 1;
      break;

    case I2CCtrl::CALIBRATION_RELEASE:
      ksm.do_release_calibration = true;
      break;

    case I2CCtrl::CALIBRATION_PRESS:
      ksm.do_press_calibration = true;
      ksm.target_key = av[0];
      break;

    case I2CCtrl::CALIBRATION_MODE_ENTER:
      for(int i = 0; i < I2CCtrl::NKEYS; i++) {
        ksm.sensors[i].calibrationInit();
      }
      ksm.calibration_mode = ksm.CALIBRATION_MODE_ENTER;
      break;

    case I2CCtrl::CALIBRATION_MODE_EXIT:
      ksm.calibration_mode = ksm.CALIBRATION_MODE_EXIT;
      break;

    case I2CCtrl::SET_LED_STATE:
      led.setState(av);
      break;

    case I2CCtrl::SET_LED_ATTRIBUTES:
      {
      struct I2CLEDAttributes lattr;
      byte *p = (byte *)&lattr;
      for(int i = 0; i < (int)sizeof(I2CLEDAttributes); i++) {
        p[i] = av[i];
      }
      led.setPattern(lattr);
      led.setBrightness(lattr.led_brightness);
      }
      break;

    case I2CCtrl::SET_KEYTEST_VAL:
      ksm.setKeytest(av);
      break;

    case I2CCtrl::SET_KEYTEST_STOP:
      ksm.clearKeytest();
      break;

    case I2CCtrl::RESET_EEPROM:
      usersigReset();
      ksm.readPressCalibration(usersigRawpressRead);
      break;

    case I2CCtrl::SET_DEBUG:
      isDebugMode = (av[0] != 0);
      dmsg.print("SET_DEBUG ");
      dmsg.print(isDebugMode ? "ON\n" : "OFF\n");
      break;

    default:
      r = -1;
  }

  return r;
}

uint8_t getval_stage = 0;
uint8_t pressed, pressed_count;
I2CKeyData keydata;
void WireRequestEvent(void) {
  byte *data;
  int n;
  uint8_t dm = 0;

  switch(i2c_ctrl) {
    case I2CCtrl::GET_VAL:
      if(getval_stage == 0) {
        I2CKeyState ks;
        ks.err = ksm.getKeyerr();
        ks.pressed = pressed = ksm.getKeypressed();
        n = pressed_count = ksm.getVal(&data);
        memcpy(&keydata, data, pressed_count);
        Wire.write((uint8_t *)&ks, sizeof(I2CKeyState));
        getval_stage = (ks.pressed ? 1 : 0); // if no key pressed, skip next stage
        dm = 1;
      } else {
        Wire.write((uint8_t *)&keydata, pressed_count);
        getval_stage = 0;
      }
      break;

    case  I2CCtrl::GET_RAWVAL:
      if((n = ksm.getRawval(&data)) < 0) return;
      Wire.write(data, n);
      dm = 2;
      break;

    case  I2CCtrl::GET_RAWRELEASE:
      if((n = ksm.getRawrelease(&data)) < 0) return;
      Wire.write(data, n);
      dm = 2;
      break;
      
    case  I2CCtrl::GET_RAWPRESS:
      if((n = ksm.getRawpress(&data)) < 0) return;
      Wire.write(data, n);
      dm = 2;
      break;
      
    case I2CCtrl::GET_SEVERAL_DATA:
      {
      I2CMCUData sdata;
      led.getLEDData(&(sdata.leddata));
      sdata.keytest = ksm.getKeytest();
      Wire.write((byte *)&sdata, sizeof(I2CMCUData));
      }
      break;

    case I2CCtrl::GET_LOOPMEASURE:
      {
      I2CLoopData data;
      mainloop.storeResults(data);
      Wire.write((uint8_t *)&data, sizeof(I2CLoopData));
      }
      break;

    case I2CCtrl::GET_MSG:
      {
      I2CMaxData msg;
      msg.len = dmsg.copy(msg.data, sizeof(msg.data));
      Wire.write((byte *)&msg, sizeof(msg));
      }
      break;

    case I2CCtrl::GET_VERSION:
      Wire.write(setI2CVersionInfo(VERSION_MAJOR, VERSION_MINOR, VERSION_PATCH, MCUNUM), sizeof(I2CVersionInfo));
      break;
  }

  if(isDebugMode && periodic_flag && dm) {
    dmsg.print("WireReqEv ctrl:");
    dmsg.print(i2c_ctrl);
    dmsg.print(",n:");
    dmsg.print(n);
    dmsg.print(",");

    if(dm == 1) {
      for(int i = 0; i < n; i++) {
        dmsg.print((int)data[i]);
        dmsg.print(',');
      }
    } else if(dm == 2) {
      for(int i = 0; i < n; i+=2) {
        dmsg.print((((int)data[i])<<8)+data[i+1]);
        dmsg.print(',');
      }
    }
    dmsg.print('\n');
  }

  i2c_ctrl = I2CCtrl::GET_VAL; // reset to default
}


void WireReceiveEvent(int n) {
  uint8_t argv[10];
  if(n < 1) {
    return;
  }
  i2c_ctrl = Wire.read();
  n--;
  int i = 0;
  while(i < n && i < (int)sizeof(argv)) {
    argv[i++] = Wire.read();
  }
  while(Wire.available()) { Wire.read(); }
  int r = evalI2CCtrl(argv);

  if(isDebugMode && periodic_flag) {
    dmsg.print("WireRecEv ");
    dmsg.print(" ctrl:");
    dmsg.print(i2c_ctrl);
    dmsg.print(", argv:");
    i = 0;
    while(i < n && i < (int)sizeof(argv)) {
      dmsg.print(argv[i++]);
      dmsg.print(',');
    }
    dmsg.print(" r:");
    dmsg.print(r);
    dmsg.print('\n');
  }

  if(r < 0) {
    i2c_ctrl = I2CCtrl::GET_RAWVAL; // send something on error
  } else if(r == 0)
    i2c_ctrl = I2CCtrl::GET_VAL; // reset to default
}
