// The packet stream's datagram (review S7): the data headers follow the fixed header (octet 5 their
// length), octet 47 the pad bits, then the data; a header-only packet has no data
// Copyright 2026, Matthew Kaufman, KA6SQG
#include <stdio.h>
#include <string.h>
#include "dmrpacket.h"
static int Bad;
static void check(char const *what,bool ok){ printf("%s %s\n",ok ? "ok  " : "FAIL",what); Bad += !ok; }
int main(void){
  static struct dmr_data_packet p;
  static uint8_t buf[DMR_PACKET_MAX];
  // Defined short data with a Motorola MNIS second header, trimmed to 21 bits
  memset(&p,0,sizeof p);
  p.slot = 2; p.color_code = 5;
  for(int i=0; i < 12; i++){ p.header.octets[i] = (uint8_t)(0xA0 + i); p.second_header.octets[i] = (uint8_t)(0xB0 + i); }
  p.header.kind = DMR_DH_DEFINED_SHORT_DATA;
  p.has_second_header = true;
  p.payload_trimmed = true;
  p.payload_length = 3; p.payload_bits = 21;
  p.payload[0] = 1; p.payload[1] = 2; p.payload[2] = 3;
  size_t n = dmr_packet_encode(buf,sizeof buf,&p,453425000);
  check("length: 48 + two headers + 3",n == 48 + 24 + 3);
  check("octet 5: 24 octets of data headers",buf[5] == 24);
  check("octet 47: 3 pad bits",buf[47] == 3);
  check("the data header, as decoded",memcmp(buf + 48,p.header.octets,12) == 0);
  check("the second header after it",memcmp(buf + 60,p.second_header.octets,12) == 0);
  check("then the data",buf[72] == 1 && buf[73] == 2 && buf[74] == 3);
  // A header-only packet (a status)
  memset(&p,0,sizeof p);
  p.header.kind = DMR_DH_STATUS_PRECODED;
  p.header.octets[0] = 0x4D;
  p.complete = true;
  n = dmr_packet_encode(buf,sizeof buf,&p,453425000);
  check("header only: 48 + 12, no data",n == 60 && buf[5] == 12 && buf[47] == 0 && buf[48] == 0x4D && (buf[3] & DMR_PACKET_COMPLETE));
  // Untrimmed: no pad count
  memset(&p,0,sizeof p);
  p.payload_length = 24; p.payload_bits = 192;
  n = dmr_packet_encode(buf,sizeof buf,&p,453425000);
  check("untrimmed: octet 47 is 0",n == 48 + 12 + 24 && buf[47] == 0);
  // Too small a buffer
  check("a buffer too small: 0",dmr_packet_encode(buf,48 + 12 + 23,&p,453425000) == 0);
  // The largest fits the maximum
  memset(&p,0,sizeof p);
  p.has_second_header = true;
  p.payload_length = DMR_DATA_MAX_OCTETS;
  check("the largest packet fits DMR_PACKET_MAX",dmr_packet_encode(buf,sizeof buf,&p,1) == DMR_PACKET_MAX);
  printf("%s\n",Bad == 0 ? "ALL PASS" : "FAILED");
  return Bad != 0;
}
