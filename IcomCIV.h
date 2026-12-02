#pragma once
#ifndef ICOMCIV_H
#define ICOMCIV_H

/*
  Minimal Icom ID-5200 CI-V driver over the Bluetooth SPP link.

  Verified on the radio (2026-12-01):
  - While KISS is on, the radio ignores CI-V on this link.
  - The KISS return frame C0 FF C0 takes the radio out of KISS.
  - 1A 00 01 turns KISS on (needs the KISS Data Band to be in FM).
  - 07 D0 / 07 D1 select band A / B (makes it MAIN), 07 D2 reads MAIN band.
  - 03 / 05 read / set the selected band's frequency (5 bytes BCD, low digit first).
  - 04 / 06 read / set mode + filter (FM = 05 01, DV = 17 01).
  Reference: Icom ID-5200A/E CI-V Reference Guide.
*/

#include "BluetoothSerial.h"

#define CIV_RADIO_ADDR 0xB8
#define CIV_CTRL_ADDR 0xE0

enum icom_band_t : uint8_t
{
  bandA = 0x00,
  bandB = 0x01,
  bandUnknown = 0xFF
};

// Raw CI-V data for one setting (as read back, minus command bytes)
struct civ_raw_t
{
  uint8_t data[8];
  uint8_t len = 0;
  bool valid() const { return len > 0; }
};

struct icom_mode_t
{
  uint8_t mode = 0xFF;   // 0x05 FM, 0x17 DV, 0x02 AM ...
  uint8_t filter = 0xFF; // 0x01 normal, 0x02 narrow
  bool valid() const { return mode != 0xFF; }
};

class IcomCIV
{
public:
  IcomCIV(BluetoothSerial &btSerial);

  // KISS control
  bool isKISSMode();   // true if the radio does not answer CI-V (KISS has the link)
  bool exitKISS();     // send C0 FF C0, then confirm CI-V answers
  bool setKISS(bool on);

  // Band / frequency / mode (operate on the selected = MAIN band)
  bool getMainBand(icom_band_t *band);
  bool selectBand(icom_band_t band);
  bool getFrequency(uint32_t *hz);
  bool setFrequency(uint32_t hz);
  bool getMode(icom_mode_t *mode);
  bool setMode(icom_mode_t mode);

  // Generic read/write of a setting: read returns the data after the command
  // bytes; write sends command + data and expects FB.
  bool readRaw(const uint8_t *cmd, size_t cmdLen, civ_raw_t *out);
  bool writeRaw(const uint8_t *cmd, size_t cmdLen, const civ_raw_t &value);
  bool setSimplex();
  bool setDuplex(uint8_t duplex); // 0x10 simplex, 0x11 DUP-, 0x12 DUP+
  bool getDuplex(uint8_t *duplex);

  // Send one CI-V command (cmd + data, without preamble/addresses/FD).
  // On success, payload holds the reply after the addresses (without FD).
  bool command(const uint8_t *body, size_t bodyLen, uint8_t *payload, size_t *payloadLen,
               uint32_t timeoutMs = 300, int retries = 2);

private:
  BluetoothSerial &btSerial;
  void drain();
  bool readFrame(uint8_t *payload, size_t *payloadLen, uint32_t timeoutMs);
  bool expectOK(const uint8_t *body, size_t bodyLen);
};

#endif
