#pragma once

#define VERSION_MAJOR 1
#define VERSION_MINOR 0
#define VERSION_PATCH 0

#include <tinyNeoPixel_Static.h>
#include "i2c_control.h"

/*
  extra_flags in arduino-cli command line option.
  -DMCUNUM=0 // 0-5
  -DDEBUG // ATTENTION: if enable DEBUG, LED will not work
  -DDUMMYMCU // act as multiple dummy MCUs for test
*/

#define PERIODIC_TERM 3000 // ms
#define KEYFAIUL_JITTER_THRESH 30 // number of jitter occurence during PERIODIC_TERM
#define KEYFAIUL_CENTER_THRESH 1000 // number of keeping center occurence during PERIODIC_TERM
#define RGBLED_PIN PIN_PB3
#define DIFF_SENSOR_MIN 200
#define DIFF_SENSOR_MAX 2000
//#define LED_RAINBOW_START 512
#define LED_RAINBOW_INCL 382
#define LED_RAINBOW_COUNTMAX ( 0xFFFF / LED_RAINBOW_INCL )


void WireRequestEvent(void);
void WireReceiveEvent(int n);
void usersigRawpressUpdate(int n, int32_t data);
int32_t usersigRawpressRead(int n);
void usersigReset();

class LED : public tinyNeoPixel {
public:
  LED(int16_t p) : tinyNeoPixel(I2CCtrl::NKEYS, p, NEO_GRB, pixels) {
    led_data.ledattr.led_ptn_release = led_data.ledattr.led_ptn_partialpress = led_data.ledattr.led_ptn_press = I2CCtrl::LED_PTN_OFF;
    for(int i = 0; i < I2CCtrl::NKEYS; i++) {
      led_data.state[i] = I2CCtrl::KEY_RELEASE;
      rainbow_count[i] = 0;
    }
    led_data.ledattr.led_brightness = 10;
  /*
  const static byte LED_PTN_OFF = 0;
  const static byte LED_PTN_RED = 1;
  const static byte LED_PTN_GREEN = 2;
  const static byte LED_PTN_BLUE = 3;
  const static byte LED_PTN_YELLOW = 4;
  const static byte LED_PTN_CYAN = 5;
  const static byte LED_PTN_MAGENTA = 6;
  const static byte LED_PTN_WHITE = 7;
  const static byte LED_PTN_RAINBOW = 8;
  */
    color[0] = Color(0,0,0);
    color[1] = Color(255,0,0);
    color[2] = Color(0,255,0);
    color[3] = Color(0,0,255);
    color[4] = Color(255,255,0);
    color[5] = Color(0,255,255);
    color[6] = Color(255,0,255);
    color[7] = Color(255,255,255);
  }
  void reset2state(); // initialize LED states. use in setup().
  void setState(byte *);
  void setPattern(I2CLEDAttributes attr);
  void ledUpdate();
  void getLEDData(I2CLEDData **);
  void getLEDData(I2CLEDData *);
  void setBrightness() { tinyNeoPixel::setBrightness(led_data.ledattr.led_brightness); }
  void setBrightness(uint8_t b) { led_data.ledattr.led_brightness = b; tinyNeoPixel::setBrightness(b); }
  void setBacklightColor();

private:
  byte pixels[I2CCtrl::NKEYS * 4];
  uint32_t color[8];
  uint32_t backlight_color = Color(0, 0, 0);
  uint16_t rainbow[I2CCtrl::NKEYS];
  uint16_t rainbow_count[I2CCtrl::NKEYS] = {};
  I2CLEDData led_data;
};


enum class SensorType : uint8_t {
    INCL,
    DECL
};

/*
class Pin {
public:
  const uint8_t num;
  Pin(uint8_t n) : num(n) {
  };
};
*/

class Jitter {
  public:
    Jitter() : ptr(0) {
      memset(jitter_count, 0, sizeof(jitter_count));
      memset(jitter_sum, 0, sizeof(jitter_sum));
      //memset(center_count, 0, sizeof(center_count));
      //memset(center_sum, 0, sizeof(center_sum));
    }

    bool period_200ms(unsigned long ms_now) { if(ms_now - last_ms >= 200) { last_ms = ms_now; return(true); } return(false); }
    void countUp(uint8_t val) {
      // check up down
      if((val > 200 && !updown_side) || (val < 50 && updown_side)) {
        period_jitter_count++;
        updown_side = !updown_side;
      }
      // check keeping mid range
      /*
      if(val > 50 && val < 200) {
        period_center_count++;
      }
      */
    }
    bool check();

    uint16_t jsum;
    //uint16_t csum;
  private:
    unsigned long last_ms = 0;
    uint16_t period_jitter_count = 0;
    //uint16_t period_center_count = 0;
    bool updown_side = 0; // 0: lower, 1: upper
    uint16_t jitter_count[15];
    //uint16_t center_count[15];
    uint16_t jitter_sum[15];
    //uint16_t center_sum[15];
    uint8_t ptr;
};

class KeySensor {
  public:
    KeySensor(uint8_t i, uint8_t p, SensorType st, uint8_t rs) : id(i), pin(p), sensortype(st), resolution(rs), val(0) {}
    void initPin() { /*pinMode(pin.num, INPUT);*/ }
    int32_t readPin();
    uint8_t readKeyVal(unsigned long ms_now);
    bool getError() { return err; }
    void setMisalign(bool m) { err_misalign = m; }
    void setRawpress(int32_t v);
    void setRawrelease(int32_t v);
    uint8_t getKeyVal() { return val; }
    int32_t getRawval() { return rawval; }
    int32_t getRawpress() { return rawpress; }
    int32_t getRawrelease() { return rawrelease; }
    int32_t releaseCalibration();
    int32_t pressCalibration();
    void calibrationInit();
    void calibration();
    int32_t calibrationSetResult();
  
    void setKeytest(I2CKeyTestData *data);
    void clearKeytest() {
      keytest = false;
    }
    bool getKeytest() {
      return(keytest);
    }

  private:
    uint8_t id;
    uint8_t pin;
    SensorType sensortype;
    uint8_t resolution;
    int32_t rawval, rawpress, rawrelease;
    uint8_t val;
    bool err;
    bool err_misalign = false;
    int32_t calibration_history[10] = {};
    int32_t calibration_weak_val = 0;
    uint8_t calibration_weak_index = 0;
    Jitter jitter;

    bool keytest = false;
    uint8_t keytest_val = 0;
    unsigned long keytest_interval = 0;
    unsigned long keytest_prev = 0;
    bool keytest_side = false;
};

class KeySensorManager {
  public:
    KeySensorManager(KeySensor (&ks)[I2CCtrl::NKEYS]) : sensors(ks) {}
    void initSensors();
    void readKeyVals(unsigned long ms_now);
    void releaseCalibration();
    void pressCalibration(void (*uspressupdate)(int, int32_t));
    void readPressCalibration(int32_t (*usread)(int));
    void calibration();
    void calibrationSaveResults(void (*uspressupdate)(int, int32_t));
    void validateUpperLowerRange();

    //int getI2CData(byte **data);
    uint8_t getKeyerr() {
      return(keyerrors[vals_active]);
    }
    uint8_t getKeypressed() {
      return(keypressed[vals_active]);
    }
    uint8_t getVal(byte **data) {
      if(data == nullptr) return -1;
      *data = (byte *)&(keyvals[vals_active]);
      return(keypressed_count[vals_active]);
    }
    int getRawval(byte **data);
    int getRawpress(byte **data);
    int getRawrelease(byte **data);
    bool do_press_calibration = false;
    bool do_release_calibration = false;
    uint8_t calibration_mode = 0;
    const static uint8_t CALIBRATION_MODE_NONE  = 0;
    const static uint8_t CALIBRATION_MODE_ENTER = 1;
    const static uint8_t CALIBRATION_MODE_EXIT  = 2;
    bool do_keyonoff = false;
    void setKeytest(byte *av);
    void clearKeytest() {
      for(int i = 0; i < I2CCtrl::NKEYS; i++) {
        sensors[i].clearKeytest();
      }
    }
    uint8_t getKeytest() {
      uint8_t kt = 0;
      for(uint8_t i = 0; i < I2CCtrl::NKEYS; i++) {
        kt |= (sensors[i].getKeytest() << i);
      }
      return(kt);
    }
    friend int evalI2CCtrl(byte *);

  private:
    KeySensor (&sensors)[I2CCtrl::NKEYS];
    uint8_t keyerrors[2] = {};
    uint8_t keypressed[2] = {};
    uint8_t keypressed_count[2] = {};
    I2CKeyData keyvals[2] = {};
    uint16_t keyvals_internal[I2CCtrl::NKEYS] = {};
    int vals_active = 0;
    int target_key = 0;
    int target_key_onoff = 0;
    uint8_t keyoff = 0;
    uint8_t keyon = 0;
    byte rawvals[I2CCtrl::NKEYS*2];
    unsigned long ms = 0;
};

class CircularBuffer : public Stream {
  public:
    CircularBuffer() {}
    void setStream(Stream *s) {
      stream = s;
    }
    uint8_t copy(uint8_t *dst, uint8_t dstlen) {
      uint8_t p_dst = 0;
      while(p_dst < dstlen && len) {
        dst[p_dst++] = buf[start++];
        if(start >= sizeof(buf)) start = 0;
        len--;
      }
      return(p_dst);
    }
    size_t write(uint8_t b) override {
      if(stream) {
        stream->write(b);
        return(1);
      }

      uint16_t pos = start + len;
      if(pos >= sizeof(buf)) pos -= sizeof(buf);
      buf[pos] = b;
      len++;
      if(len > sizeof(buf)) {
        start++;
        if(start >= sizeof(buf)) start = 0;
        len = sizeof(buf);
      }
      return(1);
    }
    int available() override { return(0); }
    int read() override { return(0); }
    int peek() override { return(0); }
    void flush() override {}
  private:
    Stream *stream = nullptr;
    uint8_t buf[1000];
    uint16_t start = 0;
    uint16_t len = 0;
};

class TimeMeasurement {
public:
  TimeMeasurement() : index(0) {}
  void measurement() {
    us[index] = micros();
    index++;
    if(index >= LOOP_MAX) {
      index = 0;
    }
  }

  void storeResults(I2CLoopData &data) {
    uint8_t i = index;
    uint8_t i_next = (i + 1) % LOOP_MAX;
    for(uint8_t cnt = 0; cnt < LOOP_MAX - 1; cnt++) {
      data.us[cnt] = us[i_next] - us[i];
      i = (i + 1) % LOOP_MAX;
      i_next = (i_next + 1) % LOOP_MAX;
    }
  }

private:
  static constexpr uint8_t LOOP_MAX = sizeof(I2CLoopData::us) / sizeof(I2CLoopData::us[0]) + 1;
  unsigned long us[LOOP_MAX];
  uint8_t index;
};

int32_t median_int32(int32_t *a, size_t n);
