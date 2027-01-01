// M17 channel coding (M17 specification 2.2): the sync bursts, the randomizer and interleaver, the
// convolutional code and its puncturing, the LICH's Golay words and the CRC; and the link setup
// data's fields, addresses and META. m17fec.c has the theory of operation
// Copyright 2026, Chris Hanson
#ifndef _M17FEC_H
#define _M17FEC_H 1

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  M17_FRAME_SYMBOLS = 192,    // 40 ms at 4800 symbols a second
  M17_SYNC_SYMBOLS = 8,
  M17_PAYLOAD_SYMBOLS = 184,
  M17_PAYLOAD_BITS = 368,     // type 4 bits: two a symbol
  M17_LSF_BYTES = 30,         // DST 6, SRC 6, TYPE 2, META 14, CRC 2
  M17_META_BYTES = 14,
  M17_LICH_BITS = 96,         // four Golay(24,12) words
  M17_LICH_CHUNK = 5,         // bytes of the LSF a LICH carries
  M17_LICH_CHUNKS = 6,
  M17_STREAM_BYTES = 18,      // frame number 2, payload 16
  M17_PAYLOAD_BYTES = 16,
  M17_PACKET_CHUNK = 25,      // bytes of the packet a packet frame carries
  M17_PACKET_FRAMES = 33,
  M17_PACKET_MAX = M17_PACKET_CHUNK * M17_PACKET_FRAMES, // the data and its CRC
};

// What a sync burst says follows (or, for the EoT, that nothing does)
enum m17_kind {
  M17_KIND_LSF,
  M17_KIND_STREAM,
  M17_KIND_PACKET,
  M17_KIND_BERT,
  M17_KIND_EOT,
  M17_KINDS,
};
// The sync bursts as symbols (+3, -3), by kind; the EoT's is its repeating pattern
extern int8_t const M17_sync[M17_KINDS][M17_SYNC_SYMBOLS];
char const *m17_kind_name(enum m17_kind kind);

// The CRC (polynomial 0x5935, preset 0xFFFF, msb first, not reflected or inverted) of n bytes
uint16_t m17_crc(uint8_t const *data,size_t n);

// The payload's soft bits, type 3 order (the randomizer and interleaver undone), from its 184 symbol
// levels (+-1, +-3 nominal). Positive is a 0 bit; the size is the confidence
void m17_payload_soft(float soft[M17_PAYLOAD_BITS],float const symbols[M17_PAYLOAD_SYMBOLS]);

// A link setup frame from its soft bits: the 30 bytes, CRC last. *errors (may be NULL): the type 3
// bits that disagree with the decoded frame encoded again. True if the CRC passes
bool m17_decode_lsf(uint8_t lsf[M17_LSF_BYTES],float const soft[M17_PAYLOAD_BITS],int *errors);

// A stream frame's link information channel
struct m17_lich {
  uint8_t chunk[M17_LICH_CHUNK]; // LSF bytes 5 * counter on
  int counter;                   // 0-5; 6 and 7 are not sent
  int corrected;                 // bits the Golay words corrected
  bool valid;                    // every word decoded (none with four errors) and the counter 0-5
};
void m17_decode_lich(struct m17_lich *lich,float const soft[M17_PAYLOAD_BITS]);
// The LSF put together from the LICH. Each chunk replaces the last one of its counter, and the six are
// checked at every chunk: joined in the middle of a superframe whose META differs from the next one's,
// the six held are of two LSFs and fail, until the next superframe's last chunk makes them one
struct m17_lich_lsf {
  uint8_t lsf[M17_LSF_BYTES];
  uint8_t have;                 // a bit map of the counters held
};
void m17_lich_reset(struct m17_lich_lsf *a);
// A valid LICH's chunk in: true when the six held make an LSF whose CRC passes (in a->lsf)
bool m17_lich_add(struct m17_lich_lsf *a,struct m17_lich const *lich);
// A stream frame's frame number and payload, from the soft bits after the LICH. *errors as above
void m17_decode_stream(uint8_t out[M17_STREAM_BYTES],float const soft[M17_PAYLOAD_BITS],int *errors);
// A packet frame: 25 bytes of the packet and the metadata byte (end of frame, bit 7; counter, bits 6-2).
// *errors as above
void m17_decode_packet(uint8_t out[M17_PACKET_CHUNK + 1],float const soft[M17_PAYLOAD_BITS],int *errors);

// ---------------- the link setup data ----------------

// An address field (6 bytes, msb first) as text: a callsign (up to 9 characters), "@ALL" for the
// broadcast address, '#' and a callsign for a hash address, "?" and the value in hex for a reserved
// or extended one. 'out' holds at least M17_ADDRESS_TEXT
enum { M17_ADDRESS_TEXT = 16 };
char *m17_address_text(char *out,uint8_t const address[6]);
uint64_t m17_address_value(uint8_t const address[6]);

// The TYPE field
enum m17_data_type { M17_DATA_RESERVED, M17_DATA, M17_DATA_VOICE, M17_DATA_VOICE_DATA };
enum m17_encryption { M17_ENCRYPTION_NONE, M17_ENCRYPTION_SCRAMBLER, M17_ENCRYPTION_AES, M17_ENCRYPTION_OTHER };
enum m17_meta_type { M17_META_TEXT, M17_META_GNSS, M17_META_EXTENDED, M17_META_RESERVED };
struct m17_type {
  bool stream;                  // else packet
  enum m17_data_type data;      // stream mode
  enum m17_encryption encryption;
  int subtype;                  // the key length's code, or (no encryption) the META type
  bool signed_stream;
  int can;                      // channel access number, 0-15
};
struct m17_type m17_type_of(uint8_t const lsf[M17_LSF_BYTES]);
char const *m17_data_name(enum m17_data_type data);
// "scrambler-8", "aes-256", ... ; NULL for none
char const *m17_encryption_name(struct m17_type t);
// The META type, when the META field is one (no encryption); else M17_META_RESERVED
enum m17_meta_type m17_meta_type(struct m17_type t);

// Text data in META: up to four 13-byte blocks, each with a control byte (the blocks of the message,
// the block this is) ahead of it
enum { M17_TEXT_BLOCK = 13, M17_TEXT_MAX = 4 * M17_TEXT_BLOCK };
struct m17_text {
  uint8_t blocks[4][M17_TEXT_BLOCK];
  uint8_t have,need;            // bit maps
};
void m17_text_reset(struct m17_text *t);
// One META field of text: true when it completes the message (or changes a complete one). A block
// already held that changes starts the message again
bool m17_text_add(struct m17_text *t,uint8_t const meta[M17_META_BYTES]);
// The message as it was sent (trailing blanks dropped), NUL terminated; "" until complete
void m17_text_get(struct m17_text const *t,char out[M17_TEXT_MAX + 1]);

// GNSS data in META
struct m17_gnss {
  int source,station;           // 4 bits each
  bool position_valid,altitude_valid,velocity_valid,radius_valid;
  double latitude,longitude;    // degrees, north and east positive
  double altitude;              // m
  double speed;                 // km/h
  int bearing;                  // degrees
  int radius;                   // m: 1 to 128
};
// False if no field is valid, or the position is out of range
bool m17_gnss_parse(struct m17_gnss *g,uint8_t const meta[M17_META_BYTES]);

// A packet's frames put together: the data and its CRC checked
struct m17_packet {
  uint8_t data[M17_PACKET_MAX];
  int length;                   // bytes so far
  int next;                     // the frame counter expected next; -1 none (wait for frame 0)
};
enum m17_packet_state { M17_PACKET_MORE, M17_PACKET_DONE, M17_PACKET_BAD };
void m17_packet_reset(struct m17_packet *p);
// One frame (m17_decode_packet()'s 26 bytes). DONE: the packet is complete and its CRC passed (its
// data is data[0 .. length-1], the CRC dropped); BAD: a frame out of order, or a CRC that failed, and
// it starts again
enum m17_packet_state m17_packet_add(struct m17_packet *p,uint8_t const frame[M17_PACKET_CHUNK + 1]);
// The protocol at the packet's start (a UTF-8-like number): its value and length, or -1 if malformed
long m17_packet_protocol(uint8_t const *data,int length,int *used);

#endif
