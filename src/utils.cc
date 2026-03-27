#include <Arduino.h>
#include <USERSIG.h>
#include "keysensor.h"

#ifdef DEBUG
extern CircularBuffer dmsg;
extern bool isDebugMode;
#endif

bool Jitter::check() {
  uint16_t subtraction_jitter_value;
  //uint16_t subtraction_center_value;
  uint8_t ptr_prev;

  subtraction_jitter_value = jitter_count[ptr];
  jitter_count[ptr] = period_jitter_count;
  //subtraction_center_value = center_count[ptr];
  //center_count[ptr] = period_center_count;
  ptr_prev = (ptr + 14) % 15;
  jitter_sum[ptr] = jitter_sum[ptr_prev] + period_jitter_count - subtraction_jitter_value;
  //center_sum[ptr] = center_sum[ptr_prev] + period_center_count - subtraction_center_value;

  bool result = false;
  //if(jitter_sum[ptr] > KEYFAIUL_JITTER_THRESH || center_sum[ptr] > KEYFAIUL_CENTER_THRESH) result = true;
  if(jitter_sum[ptr] > KEYFAIUL_JITTER_THRESH) result = true;
  jsum = jitter_sum[ptr];
  //csum = center_sum[ptr];
  ptr = (ptr + 1) % 15;

  period_jitter_count = 0;
  //period_center_count = 0;

  //if(ptr == 0) {
    //dmsg.print("Jitter sums\n");
    //for(uint8_t i = 0; i < 15; i++) {
      //dmsg.print(jitter_sum[i]);
      //dmsg.print(", ");
      //if(i % 5 == 4) dmsg.print('\n');
    //}
  //}

  return result;
}



void usersigRawpressUpdate(int n, int32_t data) {
  /*
    address: data
    0,1: USERSIG[0] * 256 + USERSIG[1] = key[0] rawpress
    2,3: key[1]
    4,5: key[2]
    6,7: key[3]
    8,9: key[4]
    10,11: key[5]
    12,13: key[6]
  */

  if(n < 0 || n > I2CCtrl::NKEYS - 1) return;
  USERSIG.update(n*2, (data>>8) & 0xff);
  USERSIG.update(n*2+1, data & 0xff);
}

int32_t usersigRawpressRead(int n) {
  if(n < 0 || n > I2CCtrl::NKEYS - 1) return -1;
  return((USERSIG.read(n*2)<<8) + USERSIG.read(n*2+1));
}

void usersigReset() {
  for(int i = 0; i < I2CCtrl::NKEYS; i++) {
    USERSIG.update(i*2, 0xff);
    USERSIG.update(i*2+1, 0xff);
  }
}

