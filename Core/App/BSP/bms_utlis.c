#include "bms_utlis.h"

// Calculates the checksum when writing to a RAM register. The checksum is the
// inverse of the sum of the bytes.
unsigned char Checksum(unsigned char *ptr, unsigned char len) {
  unsigned char i;
  unsigned char checksum = 0;

  for (i = 0; i < len; i++)
    checksum += ptr[i];

  checksum = 0xff & ~checksum;

  return (checksum);
}