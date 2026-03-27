#include <Arduino.h>
#include <Wire.h>
#include <tinyNeoPixel_Static.h>
#include <stdlib.h>
#include "i2c_control.h"
#include "keysensor.h"

#ifdef DEBUG
extern CircularBuffer dmsg;
extern bool isDebugMode;
#endif

uint8_t KeySensor::readKeyVal(unsigned long ms_now) {
  rawval = analogReadEnh(pin, resolution);
  int32_t rv = rawval;

  if(keytest) {
    if(keytest_interval == 0) {
      keytest_side = true;
    } else if(ms_now - keytest_prev > keytest_interval) {
      keytest_side = !keytest_side;
      keytest_prev = ms_now;
    }
    val = (keytest_side ? keytest_val : 0);
  }

  else if(sensortype == SensorType::INCL) {
    if(rv < rawrelease) rv = rawrelease;
    else if(rv >= rawpress) rv = rawpress - 1;
    val = ((rv - rawrelease)<<8)/(rawpress - rawrelease);
  } else {
    if(rv >= rawrelease) rv = rawrelease - 1;
    else if(rv < rawpress) rv = rawpress;
    val = 255 - ((rv - rawpress)<<8)/(rawrelease - rawpress);
  }

  err = err_misalign;

  jitter.countUp(val);
  if(jitter.period_200ms(ms_now)) {
    //dmsg.print(id);
    //dmsg.print(':');
    //dmsg.print(jitter.jsum);

    //dmsg.print(',');
    //dmsg.print(jitter.csum);
    //dmsg.print('\n');
    err |= jitter.check();

    /*
    if(isDebugMode) {
      dmsg.print("key ");
      dmsg.print(id);
      dmsg.print(", jitter err:");
      dmsg.print(err);
      dmsg.print(", jsum:");
      dmsg.print(jitter.jsum);
      dmsg.print('\n');
    }
    */

  }

  return val;
}

int32_t KeySensor::readPin() {
  return(
    (
    analogReadEnh(pin, resolution) +
    analogReadEnh(pin, resolution) +
    analogReadEnh(pin, resolution)
    ) / 3);
}

/*
bool KeySensor::checkUpperLowerError() {
  bool e = false;
  if(sensortype == SensorType::INCL) {
    int32_t diff = rawpress - rawrelease;
    if(rawpress < 0 || rawrelease < 0 || diff < DIFF_SENSOR_MIN || diff > DIFF_SENSOR_MAX) e = true;
  } else {
    int32_t diff = rawrelease - rawpress;
    if(rawpress < 0 || rawrelease < 0 || diff < DIFF_SENSOR_MIN || diff > DIFF_SENSOR_MAX) e = true;
  }
  return(e);
}
*/

void KeySensor::setRawpress(int32_t v) {
  rawpress = v;
#ifdef DEBUG
  if(isDebugMode) {
    dmsg.print("setRawpress("); 
    dmsg.print(id);
    dmsg.print("): ");
    dmsg.print(rawpress);
    dmsg.print(" err="); 
    dmsg.print(err);
    dmsg.print('\n'); 
  }
#endif
}

void KeySensor::setRawrelease(int32_t v) {
  rawrelease = v;
#ifdef DEBUG
  if(isDebugMode) {
    dmsg.print("setRawrelease("); 
    dmsg.print(id);
    dmsg.print("): ");
    dmsg.print(rawrelease);
    dmsg.print(" err="); 
    dmsg.print(err);
    dmsg.print('\n'); 
  }
#endif
}

int32_t KeySensor::releaseCalibration() {
  setRawrelease(readPin());
  return rawrelease;
}

int32_t KeySensor::pressCalibration() {
  setRawpress(readPin());
  return rawpress;
}

void KeySensor::calibrationInit() {
  calibration_weak_val = (sensortype == SensorType::INCL ? 0 : 0x7fffffff);
  calibration_weak_index = 0;
  for(uint8_t i = 0; i < sizeof(calibration_history)/sizeof(calibration_history[0]); i++) {
    calibration_history[i] = calibration_weak_val;
  }
}

void KeySensor::calibration() {
  /*
    weak_val is the weakest (minimum) value during calibration.
    keep reading sensor value in the weakest position of history[]
      if it is beyond DIFF_SENSOR_MIN from rawrelease
  */

  int32_t v = readPin();
  if(sensortype == SensorType::INCL && v - rawrelease > DIFF_SENSOR_MIN && calibration_weak_val < v) {
    calibration_history[calibration_weak_index] = v;
    calibration_weak_val = v;
    for(uint8_t l = 0; l < sizeof(calibration_history)/sizeof(calibration_history[0]); l++) {
      if(calibration_weak_val > calibration_history[l]) {
        calibration_weak_val = calibration_history[l];
        calibration_weak_index = l;
      }
    }
  } else if(sensortype == SensorType::DECL && rawrelease - v > DIFF_SENSOR_MIN && calibration_weak_val > v) {
    calibration_history[calibration_weak_index] = v;
    calibration_weak_val = v;
    for(uint8_t l = 0; l < sizeof(calibration_history)/sizeof(calibration_history[0]); l++) {
      if(calibration_weak_val < calibration_history[l]) {
        calibration_weak_val = calibration_history[l];
        calibration_weak_index = l;
      }
    }
  }
}

int32_t KeySensor::calibrationSetResult() {
  int32_t v = 0;
  uint8_t count = 0;
#ifdef DEBUG
  if(isDebugMode) {
    dmsg.print("cal_his: ");
  }
#endif
  for(uint8_t i = 0; i < sizeof(calibration_history)/sizeof(calibration_history[0]); i++) {
    if((sensortype == SensorType::INCL && calibration_history[i] - rawrelease > DIFF_SENSOR_MIN)
      || (sensortype == SensorType::DECL && rawrelease - calibration_history[i] > DIFF_SENSOR_MIN)) {
#ifdef DEBUG
      if(isDebugMode) {
        dmsg.print(calibration_history[i]);
        dmsg.print(", ");
      }
#endif
      v += calibration_history[i];
      count++;
    }
  }
  if(count > 5) {
    v /= count;
    setRawpress(v);
  } else v = 0;
#ifdef DEBUG
  if(isDebugMode) {
    dmsg.print("\ncnt=");
    dmsg.print(count);
    dmsg.print(", v=");
    dmsg.print(v);
    dmsg.print('\n');
  }
#endif

  return(v);
}

void KeySensor::setKeytest(I2CKeyTestData *data){
  keytest = true;
  keytest_val = data->val;
  keytest_interval = ((unsigned long)(data->interval[0]) << 8) + data->interval[1];
  keytest_prev = 0;
  keytest_side = false;

  if(isDebugMode) {
    dmsg.print("keytest key ");
    dmsg.print(data->key);
    dmsg.print(", val ");
    dmsg.print(keytest_val);
    dmsg.print(", interval ");
    dmsg.print(keytest_interval);
    dmsg.print('\n');
  }
}


void KeySensorManager::initSensors() {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    sensors[i].initPin();
  }
}

void KeySensorManager::readPressCalibration(int32_t (*usread)(int)) {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    sensors[i].setRawpress(usread(i));
  }
}

void KeySensorManager::readKeyVals(unsigned long ms_now) {
  I2CKeyData &kd = keyvals[1-vals_active];
  uint8_t &ke = keyerrors[1-vals_active];
  uint8_t &kp = keypressed[1-vals_active];
  uint8_t &kpc = keypressed_count[1-vals_active];
  ke = 0;
  kp = 0;
  kpc = 0;

  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
#if SMOOTH < 2
      keyvals_internal[i] = sensors[i].readKeyVal(ms_now);
#else
      keyvals_internal[i] = (keyvals_internal[i] * (SMOOTH - 1) + sensors[i].readKeyVal(ms_now)) / SMOOTH;
#endif
    if(keyvals_internal[i] >= 10) {
      kd.val[kpc++] = keyvals_internal[i];
      kp |= (1 << i);
    }
    ke |= (sensors[i].getError() << i);
  }

  vals_active = 1 - vals_active;
}

void KeySensorManager::releaseCalibration() {
  uint32_t v = 0;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    sensors[i].releaseCalibration();
    v += sensors[i].getRawrelease();
  }
  /*
  v /= I2CCtrl::NKEYS;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    if(sensors[i].getRawrelease() > v * 1.2 || sensors[i].getRawrelease() < v * 0.8) {
      sensors[i].setMisalign(true);
    }
  }
  */

#ifdef DEBUG
  if(isDebugMode) {
    dmsg.print("relCal() ");
    for(int i = 0; i < I2CCtrl::NKEYS; i++) {
      dmsg.print(sensors[i].getRawrelease());
      dmsg.print(',');
    }
    dmsg.print('\n');
  }
#endif
}

// one key one time measurement.
void KeySensorManager::pressCalibration(void (*uspressupdate)(int, int32_t)) {
  if(target_key >= 0 && target_key < I2CCtrl::NKEYS) {
    int32_t v = sensors[target_key].pressCalibration();
    uspressupdate(target_key, v);
#ifdef DEBUG
    if(isDebugMode) {
      dmsg.print("preCal(");
      dmsg.print(target_key);
      dmsg.print(") ");
      //dmsg.print(usersigRawpressRead(press_calibration_key));
      dmsg.print(v);
      dmsg.print('\n');
    }
#endif
  }
}

void KeySensorManager::calibration() {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    sensors[i].calibration();
  }
}

void KeySensorManager::calibrationSaveResults(void (*uspressupdate)(int, int32_t)) {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    int32_t v = sensors[i].calibrationSetResult();
    if(v) uspressupdate(i, v);
  }
}

void KeySensorManager::validateUpperLowerRange() {
  int32_t v[I2CCtrl::NKEYS];

  // check rawpress outliers
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    v[i] = sensors[i].getRawpress();
  }
  int32_t median_p = median_int32(v, I2CCtrl::NKEYS);
  //if(isDebugMode)
  {
    dmsg.print("validate Rawpress: ");
    dmsg.print("median=");
    dmsg.print(median_p);
    dmsg.print(", ");
  }
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    float ratio = (float)v[i] / median_p;
    //if(isDebugMode)
    {
      dmsg.print(i);
      dmsg.print(":");
      dmsg.print(ratio);
      dmsg.print(' ');
    }
    if(ratio > 1.5 || ratio < 0.5 || v[i] > 10000 || v[i] < 0) {
      sensors[i].setMisalign(true);
    } else sensors[i].setMisalign(false); // clear misalign once
  }
  //if(isDebugMode)
    dmsg.print('\n');

  // check rawrelease outliers
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    v[i] = sensors[i].getRawrelease();
  }
  int32_t median_r = median_int32(v, I2CCtrl::NKEYS);
  //if(isDebugMode)
  {
    dmsg.print("validate Rawrelease: ");
    dmsg.print("median=");
    dmsg.print(median_r);
    dmsg.print(", ");
  }
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    float ratio = (float)v[i] / median_r;
    //if(isDebugMode)
    {
      dmsg.print(i);
      dmsg.print(":");
      dmsg.print(ratio);
      dmsg.print(", ");
    }
    if(ratio > 1.5 || ratio < 0.5 || abs(v[i] - sensors[i].getRawpress()) < 200) {
      sensors[i].setMisalign(true);
      // if it's already misaligned, keep it.
    }
  }
  //if(isDebugMode)
    dmsg.print('\n');
}

int KeySensorManager::getRawval(byte **data) {
  if(data == nullptr) return -1;

  *data = rawvals;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    int32_t v = sensors[i].getRawval();
    rawvals[i*2] = (v>>8) & 0xff;
    rawvals[i*2+1] = v & 0xff;
  }

  return(sizeof(rawvals)/sizeof(byte));
}

int KeySensorManager::getRawpress(byte **data) {
  if(data == nullptr) return -1;

  *data = rawvals;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    int32_t v = sensors[i].getRawpress();
    rawvals[i*2] = (v>>8) & 0xff;
    rawvals[i*2+1] = v & 0xff;
  }

  return(sizeof(rawvals)/sizeof(byte));
}

int KeySensorManager::getRawrelease(byte **data) {
  if(data == nullptr) return -1;

  *data = rawvals;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    int32_t v = sensors[i].getRawrelease();
    rawvals[i*2] = (v>>8) & 0xff;
    rawvals[i*2+1] = v & 0xff;
  }

  return(sizeof(rawvals)/sizeof(byte));
}

/*
int KeySensorManager::getI2CData(uint8_t i2cc, byte **data) {
  if(data == nullptr) return -1;
#ifdef DUMMYMCUS
  uint8_t iaddr = Wire.getIncomingAddress();
#endif

  switch(i2cc) {
    case I2CCtrl::GET_VAL:
#ifdef DUMMYMCUS
      for(int i = 0; i < I2CCtrl::NKEYS; i++) {
        keyvals[vals_active].val[i] = iaddr;
      }
#endif
      *data = (byte *)&(keyvals[vals_active]);
      return(sizeof(keyvals[0]));
      break;

    case I2CCtrl::GET_RAWVAL:
    case I2CCtrl::GET_RAWRELEASE:
    case I2CCtrl::GET_RAWPRESS:
      int32_t v;
      *data = rawvals;
      for(int i = 0; i < I2CCtrl::NKEYS; i++) {
        v = (i2cc == I2CCtrl::GET_RAWVAL ? sensors[i].getRawval() : (i2cc == I2CCtrl::GET_RAWRELEASE ? sensors[i].getRawrelease() : sensors[i].getRawpress()));
        rawvals[i*2] = (v>>8) & 0xff;
        rawvals[i*2+1] = v & 0xff;
      }

      return(sizeof(rawvals)/sizeof(byte));
      break;

    default:
      return -1;
  }
}
*/

void KeySensorManager::setKeytest(byte *av) {
  I2CKeyTestData *data = (I2CKeyTestData *)av;
  sensors[data->key].setKeytest(data);
}


int32_t median_int32(int32_t *a, size_t n) {
  if(n < 1 || n > I2CCtrl::NKEYS) return -1;
  if(n == 1) return a[0];

  int32_t b[I2CCtrl::NKEYS];
  memcpy(b, a, n * sizeof(int32_t));

  for (size_t i = 1; i < n; i++) {
    int32_t v = b[i];
    size_t j = i;
    while (j > 0 && b[j-1] > v) {
      b[j] = b[j-1];
      j--;
    }
    b[j] = v;
  }

  return b[n / 2];
}
