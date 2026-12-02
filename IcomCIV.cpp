#include <ArduinoLog.h>
#include "IcomCIV.h"

IcomCIV::IcomCIV(BluetoothSerial &btSerial) : btSerial(btSerial) {}

void IcomCIV::drain()
{
  while (btSerial.available())
  {
    btSerial.read();
  }
}

/*
  Read frames until one addressed to us (FE FE E0 B8 ... FD) arrives.
  Frames to other addresses (e.g. transceive broadcasts to 00) are skipped.
*/
bool IcomCIV::readFrame(uint8_t *payload, size_t *payloadLen, uint32_t timeoutMs)
{
  uint8_t frame[64];
  size_t len = 0;
  unsigned long start = millis();

  while (millis() - start < timeoutMs)
  {
    if (!btSerial.available())
    {
      delay(2);
      continue;
    }
    uint8_t b = btSerial.read();

    if (len < 2)
    {
      // Wait for the FE FE preamble
      frame[len] = b;
      len = (b == 0xFE) ? len + 1 : 0;
      continue;
    }
    if (b == 0xFE && len == 2)
    {
      continue; // extra preamble byte
    }
    if (len >= sizeof(frame))
    {
      len = 0;
      continue;
    }
    frame[len++] = b;

    if (b == 0xFD)
    {
      // frame = FE FE to from payload... FD
      if (len >= 5 && frame[2] == CIV_CTRL_ADDR && frame[3] == CIV_RADIO_ADDR)
      {
        *payloadLen = len - 5;
        memcpy(payload, &frame[4], *payloadLen);
        return true;
      }
      len = 0; // not for us
    }
  }
  return false;
}

bool IcomCIV::command(const uint8_t *body, size_t bodyLen, uint8_t *payload, size_t *payloadLen,
                      uint32_t timeoutMs, int retries)
{
  uint8_t frame[32];
  if (bodyLen + 5 > sizeof(frame))
  {
    return false;
  }
  frame[0] = 0xFE;
  frame[1] = 0xFE;
  frame[2] = CIV_RADIO_ADDR;
  frame[3] = CIV_CTRL_ADDR;
  memcpy(&frame[4], body, bodyLen);
  frame[4 + bodyLen] = 0xFD;

  for (int attempt = 0; attempt <= retries; attempt++)
  {
    drain();
    btSerial.write(frame, bodyLen + 5);
    if (readFrame(payload, payloadLen, timeoutMs))
    {
      return true;
    }
  }
  return false;
}

bool IcomCIV::expectOK(const uint8_t *body, size_t bodyLen)
{
  uint8_t reply[32];
  size_t replyLen = 0;
  if (!command(body, bodyLen, reply, &replyLen))
  {
    Log.warningln("CI-V: no reply to %X", body[0]);
    return false;
  }
  if (replyLen == 1 && reply[0] == 0xFB)
  {
    return true;
  }
  Log.warningln("CI-V: NG for %X", body[0]);
  return false;
}

bool IcomCIV::isKISSMode()
{
  uint8_t reply[16];
  size_t len;
  const uint8_t body[] = {0x03};
  // One quick probe, one retry: if CI-V is silent, KISS has the link.
  return !command(body, sizeof(body), reply, &len, 250, 1);
}

bool IcomCIV::exitKISS()
{
  const uint8_t kissReturn[] = {0xC0, 0xFF, 0xC0};
  for (int attempt = 0; attempt < 3; attempt++)
  {
    btSerial.write(kissReturn, sizeof(kissReturn));
    btSerial.flush();
    delay(300);
    drain();
    if (!isKISSMode())
    {
      return true;
    }
  }
  Log.errorln("CI-V: radio did not leave KISS");
  return false;
}

bool IcomCIV::setKISS(bool on)
{
  const uint8_t body[] = {0x1A, 0x00, uint8_t(on ? 0x01 : 0x00)};
  return expectOK(body, sizeof(body));
}

bool IcomCIV::getMainBand(icom_band_t *band)
{
  uint8_t reply[16];
  size_t len;
  const uint8_t body[] = {0x07, 0xD2};
  if (command(body, sizeof(body), reply, &len) && len == 3 && reply[0] == 0x07 && reply[1] == 0xD2)
  {
    *band = reply[2] == 0x01 ? bandB : bandA;
    return true;
  }
  return false;
}

bool IcomCIV::selectBand(icom_band_t band)
{
  const uint8_t body[] = {0x07, uint8_t(band == bandB ? 0xD1 : 0xD0)};
  return expectOK(body, sizeof(body));
}

bool IcomCIV::getFrequency(uint32_t *hz)
{
  uint8_t reply[16];
  size_t len;
  const uint8_t body[] = {0x03};
  if (!command(body, sizeof(body), reply, &len) || len != 6 || reply[0] != 0x03)
  {
    return false;
  }
  // 5 bytes BCD, least significant pair first
  uint32_t value = 0;
  for (int i = 5; i >= 1; i--)
  {
    value = value * 100 + (reply[i] >> 4) * 10 + (reply[i] & 0x0F);
  }
  *hz = value;
  return true;
}

bool IcomCIV::setFrequency(uint32_t hz)
{
  uint8_t body[6] = {0x05};
  uint32_t v = hz;
  for (int i = 1; i <= 5; i++)
  {
    uint8_t lo = v % 10;
    v /= 10;
    uint8_t hi = v % 10;
    v /= 10;
    body[i] = (hi << 4) | lo;
  }
  return expectOK(body, sizeof(body));
}

bool IcomCIV::getMode(icom_mode_t *mode)
{
  uint8_t reply[16];
  size_t len;
  const uint8_t body[] = {0x04};
  if (command(body, sizeof(body), reply, &len) && len >= 2 && reply[0] == 0x04)
  {
    mode->mode = reply[1];
    mode->filter = len >= 3 ? reply[2] : 0x01;
    return true;
  }
  return false;
}

bool IcomCIV::setMode(icom_mode_t mode)
{
  const uint8_t body[] = {0x06, mode.mode, mode.filter};
  return expectOK(body, sizeof(body));
}

bool IcomCIV::readRaw(const uint8_t *cmd, size_t cmdLen, civ_raw_t *out)
{
  uint8_t reply[32];
  size_t len = 0;
  if (!command(cmd, cmdLen, reply, &len) || len <= cmdLen || memcmp(reply, cmd, cmdLen) != 0)
  {
    out->len = 0;
    return false;
  }
  size_t n = len - cmdLen;
  if (n > sizeof(out->data))
  {
    n = sizeof(out->data);
  }
  memcpy(out->data, reply + cmdLen, n);
  out->len = n;
  return true;
}

bool IcomCIV::writeRaw(const uint8_t *cmd, size_t cmdLen, const civ_raw_t &value)
{
  uint8_t body[16];
  if (!value.valid() || cmdLen + value.len > sizeof(body))
  {
    return false;
  }
  memcpy(body, cmd, cmdLen);
  memcpy(body + cmdLen, value.data, value.len);
  return expectOK(body, cmdLen + value.len);
}

bool IcomCIV::getDuplex(uint8_t *duplex)
{
  const uint8_t cmd[] = {0x0F};
  civ_raw_t v;
  if (readRaw(cmd, sizeof(cmd), &v))
  {
    *duplex = v.data[0];
    return true;
  }
  return false;
}

bool IcomCIV::setDuplex(uint8_t duplex)
{
  if (duplex != 0x10 && duplex != 0x11 && duplex != 0x12)
  {
    return false;
  }
  // The radio answers NG when asked for the duplex it already has (frequency
  // changes can set it automatically), so only send it when it differs.
  uint8_t current = 0;
  if (getDuplex(&current) && current == duplex)
  {
    return true;
  }
  const uint8_t body[] = {duplex};
  return expectOK(body, sizeof(body));
}

bool IcomCIV::setSimplex() { return setDuplex(0x10); }
