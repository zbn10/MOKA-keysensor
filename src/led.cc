#include <tinyNeoPixel_Static.h>
#include "i2c_control.h"
#include "keysensor.h"

#ifdef DEBUG
extern CircularBuffer dmsg;
extern bool isDebugMode;
#endif

extern KeySensor ks[I2CCtrl::NKEYS];

void LED::reset2state() {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    uint32_t c;
    switch(led_data.state[i]) {
      case I2CCtrl::KEY_RELEASE:
        c = led_data.ledattr.led_ptn_release;
        break;
      case I2CCtrl::KEY_PARTIALPRESS:
        c = led_data.ledattr.led_ptn_partialpress;
        break;
      case I2CCtrl::KEY_PRESS:
        c = led_data.ledattr.led_ptn_press;
        break;
    }
    setPixelColor(i, color[c]);
  }
}

void LED::setState(byte *av) {
  for(int i = I2CCtrl::NKEYS - 1; i >= 0; i--) {
    uint8_t s = av[i/4] & 3;
    av[i/4] >>= 2;
    if(s) {
      led_data.state[i] = s;
      uint8_t ptn =
        (s == I2CCtrl::KEY_RELEASE ? led_data.ledattr.led_ptn_release :
          (s == I2CCtrl::KEY_PARTIALPRESS ? led_data.ledattr.led_ptn_partialpress : led_data.ledattr.led_ptn_press));
      if(ptn == I2CCtrl::LED_PTN_RAINBOW) {
        rainbow[i] = LED_RAINBOW_INCL;
        rainbow_count[i] = LED_RAINBOW_COUNTMAX;
      }
      //else setPixelColor(i, color[ptn]);
    }
  }
}

void LED::setPattern(I2CLEDAttributes attr) {
  // rainbow is allowed on RELEASE only
  led_data.ledattr.led_ptn_release = (attr.led_ptn_release <= I2CCtrl::LED_PTN_RAINBOW ? attr.led_ptn_release : I2CCtrl::LED_PTN_OFF);
  led_data.ledattr.led_ptn_partialpress = (attr.led_ptn_partialpress < I2CCtrl::LED_PTN_RAINBOW ? attr.led_ptn_partialpress : I2CCtrl::LED_PTN_OFF);
  led_data.ledattr.led_ptn_press = (attr.led_ptn_press < I2CCtrl::LED_PTN_RAINBOW ? attr.led_ptn_press : I2CCtrl::LED_PTN_OFF);
  led_data.ledattr.led_ptn_alert = (attr.led_ptn_alert < I2CCtrl::LED_PTN_RAINBOW ? attr.led_ptn_alert : I2CCtrl::LED_PTN_OFF);
  led_data.ledattr.led_backlight = attr.led_backlight;
  led_data.ledattr.backlight_enable = attr.backlight_enable;

  setBacklightColor();
}

void LED::setBacklightColor() {
  if(led_data.ledattr.backlight_enable) {
    uint8_t ptn = led_data.ledattr.led_ptn_release;
    if(ptn >= I2CCtrl::LED_PTN_RAINBOW) {
      ptn = I2CCtrl::LED_PTN_WHITE;
    }
    uint32_t r = ((color[ptn] & 0xff0000) * led_data.ledattr.led_backlight / 255) & 0xff0000;
    uint32_t g = ((color[ptn] & 0x00ff00) * led_data.ledattr.led_backlight / 255) & 0x00ff00;
    uint32_t b = ((color[ptn] & 0x0000ff) * led_data.ledattr.led_backlight / 255) & 0x0000ff;
    backlight_color = r | g | b;

  } else {
    backlight_color = Color(0, 0, 0);
  }

  //dmsg.print("baclklight color:");
  //dmsg.print(backlight_color, HEX);
  //dmsg.print(", backlight:");
  //dmsg.print(led_data.ledattr.led_backlight);
  //dmsg.print(", release ptn:");
  //dmsg.print(ptn);
  //dmsg.print('\n');
}

unsigned long ledupdate_us = 0;
void LED::ledUpdate() {
  unsigned long now = micros();
  unsigned long diff = now - ledupdate_us;

  if(diff < 2000) return;
  ledupdate_us = now;
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    uint8_t ptn;
    bool backlight_on = false;
    if(ks[i].getError()) {
      ptn = led_data.ledattr.led_ptn_alert;
    } else {
      switch(led_data.state[i]) {
        case I2CCtrl::KEY_RELEASE:
          ptn = led_data.ledattr.led_ptn_release;
          backlight_on = (led_data.ledattr.led_backlight > 0);
          break;
        case I2CCtrl::KEY_PARTIALPRESS:
          ptn = led_data.ledattr.led_ptn_partialpress;
          break;
        case I2CCtrl::KEY_PRESS:
          ptn = led_data.ledattr.led_ptn_press;
          break;
      }
    }

    if(ptn == I2CCtrl::LED_PTN_RAINBOW) {
      if(rainbow_count[i]) {
        if(--rainbow_count[i]) {
          setPixelColor(i, gamma32(ColorHSV(rainbow[i], 255, 255)));
          rainbow[i]+=LED_RAINBOW_INCL;
        } else {
          setPixelColor(i, color[I2CCtrl::LED_PTN_OFF]);
        }
      } else {
        setPixelColor(i, (backlight_on ? backlight_color : 0));
      }
    } else {
      setPixelColor(i, (backlight_on ? backlight_color : color[ptn]));
    }
  }

  if(canShow()) show();
}

void LED::getLEDData(I2CLEDData **data) {
  led_data.ledattr.led_brightness = getBrightness();
  *data = &led_data;
}

void LED::getLEDData(I2CLEDData *data) {
  led_data.ledattr.led_brightness = getBrightness();
  if(data) memcpy(data, &led_data, sizeof(I2CLEDData));
}
