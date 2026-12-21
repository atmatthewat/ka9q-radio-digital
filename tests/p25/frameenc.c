// frameenc: the encoding the vocoder frame streams' status carries is 12, the value on the wire,
// whatever ka9q-radio's enum encoding holds around it (p25audio.h)
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include "rtp.h"
#include "p25audio.h"
int main(void){
  int const e = (int)P25_FRAME_ENCODING;
  printf("%s P25_FRAME_ENCODING is %d (want 12); this ka9q-radio's UNUSED_ENCODING is %d\n",
         e == 12 ? "PASS" : "FAIL",e,(int)UNUSED_ENCODING);
  return e != 12;
}
