/*
  ID-5200 Link: BLE (iPhone) <-> Bluetooth Classic SPP (Icom ID-5200) KISS bridge.
  Derived from B.B. Link (c) 2024 Island Magic Co.

  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  Differences from B.B. Link:
  - Icom CI-V rig control instead of Kenwood commands. CI-V shares the SPP
    link with KISS: leave KISS with C0 FF C0, send CI-V, re-enable KISS with
    CI-V 1A 00 01. On app connect, the data band (B) is tuned to the APRS
    frequency; RadioMail QSY requests are honoured; on disconnect the band's
    original frequency/mode is restored.
  - Discovery matches Icom radios by name ("ICOM BT(...)") instead of the
    Kenwood class-of-device.
  - If no radio is paired at boot, the adapter scans and pairs with the first
    Icom radio it finds (radio must be in Pairing Reception). The B.B. Link
    Configurator app is therefore optional.
*/

#include <ArduinoLog.h>
#include "Bridge.h"
#include "Adapter.h"

/*
  BLE KISS TNC service, as used by RadioMail, aprs.fi, etc.
  https://github.com/hessu/aprs-specs/blob/master/BLE-KISS-API.md
*/
#define SERVICE_UUID "00000001-ba2a-46c9-ae49-01b0961f68bb"
#define TX_UUID "00000002-ba2a-46c9-ae49-01b0961f68bb" // App -> adapter (from the app's point of view)
#define RX_UUID "00000003-ba2a-46c9-ae49-01b0961f68bb" // Adapter -> app

#define BYTE_TRANSMIT_TIME 7             // ~ms per byte at 1200 baud, used for the activity LED only
#define RETRY_BTC_CONNECT_INTERVAL 15000 // Retry the radio connection every x ms
#define AUTO_PAIR_RESCAN_INTERVAL 65000  // Restart discovery after the ~61 s inquiry window ends
const size_t RX_BUF_SIZE = 512;

const char PREF_RADIO_NAME[] = "radioName";
const char PREF_RADIO_ADDRESS[] = "radioAddress";
const char PREF_RIG_CTRL[] = "rigCtrl";

extern Adapter *adapter;

static void connectToBluetooth(void *address)
{
  Log.traceln("BTC: connecting to radio SPP");
  // Authenticate + encrypt so the adapter initiates pairing (Icom passkey 0000).
  adapter->bridge.btSerial.connect((uint8_t *)address, 0, ESP_SPP_SEC_ENCRYPT | ESP_SPP_SEC_AUTHENTICATE, ESP_SPP_ROLE_MASTER);
  vTaskDelete(NULL);
}

Bridge::Bridge(String adapterName) : bleDisconnectedState([this] { bleDisconnectedEnter(); }, [this] { bleDisconnectedUpdate(); }, [this] { bleDisconnectedExit(); }),
                                     bleConnectedState([this] { bleConnectedEnter(); }, [this] { bleConnectedUpdate(); }, [this] { bleConnectedExit(); }),
                                     bleStateMachine(bleDisconnectedState),
                                     btcDisconnectedState([this] { btcDisconnectedEnter(); }, [this] { btcDisconnectedUpdate(); }, [this] { btcDisconnectedExit(); }),
                                     btcConnectedState([this] { btcConnectedEnter(); }, [this] { btcConnectedUpdate(); }, [this] { btcConnectedExit(); }),
                                     btcDiscoveryState([this] { btcDiscoveryEnter(); }, [this] { btcDiscoveryUpdate(); }, [this] { btcDiscoveryExit(); }),
                                     btcStateMachine(btcDisconnectedState),
                                     adapterName(adapterName),
                                     cmdQueue(10)
{
}

bool Bridge::init()
{
  Log.traceln("Bridge: init");
  rxLingerUntil = millis();
  txLingerUntil = millis();

  preferences.begin(PREFERENCES_NAMESPACE, true);
  useRigControl = preferences.getBool(PREF_RIG_CTRL, true);
  preferences.end();
  Log.infoln("Rig control: %s, APRS frequency on connect: %l Hz", useRigControl ? "on" : "off", (long)APRS_FREQUENCY_HZ);

  bool ok = initBTC();
  if (ok)
  {
    lookUpLastPairedDevice();
    if (!connectToPairedDevice)
    {
      Log.infoln("No radio paired: scanning for an Icom radio in Pairing Reception mode");
      autoPair = true;
      btcStateMachine.transitionTo(btcDiscoveryState);
    }
  }

  return (initBLE() && ok);
}

void Bridge::perform()
{
  bleStateMachine.update();
  btcStateMachine.update();

  // Start the session first, so a frequency request that arrived with the
  // connection is handled after it (and wins over the APRS default).
  if (isReady() && !sessionActive)
  {
    sessionActive = true;
    startSession();
  }

  // Process commands received from BLE (or queued by auto-pair)
  while (!cmdQueue.isEmpty())
  {
    processingCmdQueue = true;
    extended_hw_cmd_t cmd = cmdQueue.dequeue();
    processExtendedHardwareCommand(&cmd);
  }
  processingCmdQueue = false;

  if (sessionActive && aprsTunePending)
  {
    int kind = heldTxLen > 0 ? classifyHeldTx() : 0;
    if (kind == 1)
    {
      tuneAPRSNow("app sent an APRS frame");
    }
    else if (kind == 2)
    {
      startPacketSession("app sent modem settings or a connect frame");
    }
    else if ((long)(millis() - aprsTuneDueAt) >= 0)
    {
      tuneAPRSNow("app sent nothing");
    }
  }

  if (isReady() && !rigBusy)
  {
    uint8_t rxBuf[RX_BUF_SIZE];
    size_t maxChunk = mtuSize > 3 ? mtuSize - 3 : 20; // ATT notification payload = MTU - 3
    if (maxChunk > RX_BUF_SIZE)
    {
      maxChunk = RX_BUF_SIZE;
    }

    size_t rxLen = 0;
    while (btSerial.available() && rxLen < maxChunk)
    {
      rxBuf[rxLen++] = btSerial.read();
    }
    if (rxLen > 0)
    {
      Log.traceln("BLE < BTC: %i", rxLen);
      setRxLinger(BYTE_TRANSMIT_TIME * rxLen);
      pRx->setValue(rxBuf, rxLen);
      pRx->notify();
    }
  }
  else if (btcConnected() && !bleStateMachine.isInState(bleConnectedState))
  {
    // Debug: no app connected, so print anything the radio sends as hex.
    char hex[3 * 64 + 1];
    size_t n = 0;
    while (btSerial.available() && n < 64)
    {
      sprintf(&hex[3 * n], "%02X ", btSerial.read());
      n++;
    }
    if (n > 0)
    {
      Log.infoln("RADIO > %s", hex);
    }
  }
}

void Bridge::sendRaw(const uint8_t *data, size_t len)
{
  if (!btcConnected())
  {
    Log.warningln("Not connected to radio");
    return;
  }
  char hex[3 * 64 + 1] = {0};
  for (size_t i = 0; i < len && i < 64; i++)
  {
    sprintf(&hex[3 * i], "%02X ", data[i]);
  }
  Log.infoln("RADIO < %s", hex);
  btSerial.write(data, len);
}

void Bridge::disconnect()
{
  clearAllPendingBTCData();
  connectToPairedDevice = false;
  btSerial.disconnect();
}

void Bridge::factoryReset()
{
  disconnect();
  clearPairedDevices();
  preferences.begin(PREFERENCES_NAMESPACE, false);
  preferences.clear();
  preferences.end();
  esp_restart();
}

String Bridge::getAdapterName() { return adapterName; }

bool Bridge::isReady()
{
  return (bleStateMachine.isInState(bleConnectedState) && btcStateMachine.isInState(btcConnectedState));
}

bool Bridge::btcConnected() { return btcStateMachine.isInState(btcConnectedState); }
bool Bridge::btcDiscovery() { return btcStateMachine.isInState(btcDiscoveryState); }
bool Bridge::isTx() { return (txLingerUntil > millis()); }
bool Bridge::isRx() { return (rxLingerUntil > millis()); }

bool Bridge::initBTC()
{
  Log.traceln("Bridge: initBTC");
  btSerial.enableSSP();
  btSerial.setPin("0000"); // Icom Bluetooth passkey

  btSerial.onConfirmRequest([this](uint32_t num) { onBTConfirmRequestCallback(num); });
  btSerial.onAuthComplete([this](bool success) { onBTAuthCompleteCallback(success); });

  if (!btSerial.begin(adapterName, true))
  {
    Log.fatalln("FATAL: BTC init failed !!!!!");
    return false;
  }
  return true;
}

bool Bridge::initBLE()
{
  Log.traceln("Bridge: initBLE");

  BLEDevice::init(adapterName.c_str());
  pBLEServer = BLEDevice::createServer();
  pBLEServer->setCallbacks(this);

  BLEService *pService = pBLEServer->createService(SERVICE_UUID);

  // Spec says the app writes with response; accept both.
  pTx = pService->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRx = pService->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  pRx->addDescriptor(new BLE2902());

  pRx->setAccessPermissions(ESP_GATT_PERM_READ);
  pTx->setAccessPermissions(ESP_GATT_PERM_WRITE);

  pTx->setCallbacks(this);
  pRx->setCallbacks(this);

  pService->start();
  return true;
}

BLEServer *Bridge::getBLEServer() { return pBLEServer; }

void Bridge::startAdvertisingBLE()
{
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06); // helps with iPhone connection issues
  BLEDevice::startAdvertising();
}

void Bridge::stopAdvertisingBLE() { BLEDevice::stopAdvertising(); }

void Bridge::clearAllPendingBTCData()
{
  if (btSerial.connected())
  {
    btSerial.flush();
    while (btSerial.available())
    {
      btSerial.read();
    }
  }
}

void Bridge::lookUpLastPairedDevice()
{
  int count = esp_bt_gap_get_bond_device_num();
  clearRemoteDeviceInfo();

  if (!count)
  {
    Log.infoln("No paired device found");
    clearStoredPairedDeviceInfo();
    return;
  }

  Log.infoln("Found %i paired device(s)", count);
  if (count > PAIR_MAX_DEVICES)
  {
    count = PAIR_MAX_DEVICES;
  }

  if (esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr) != ESP_OK)
  {
    return;
  }

  preferences.begin(PREFERENCES_NAMESPACE, true);
  String radioName = preferences.getString(PREF_RADIO_NAME, "");
  uint8_t radioAddress[ESP_BD_ADDR_LEN] = {0};
  preferences.getBytes(PREF_RADIO_ADDRESS, radioAddress, ESP_BD_ADDR_LEN);
  preferences.end();

  for (int i = 0; i < count; i++)
  {
    if (BTAddress(radioAddress).equals(BTAddress(pairedDeviceBtAddr[i])))
    {
      Log.infoln("Paired radio: %s %s", radioName.c_str(), BTAddress(radioAddress).toString().c_str());
      memcpy(remoteAddress, pairedDeviceBtAddr[i], ESP_BD_ADDR_LEN);
      strncpy(remoteName, radioName.c_str(), MAX_BTC_DEVICE_NAME_LEN - 1);
      remoteName[MAX_BTC_DEVICE_NAME_LEN - 1] = '\0';
      connectToPairedDevice = true;
      return;
    }
  }

  Log.infoln("Bonded device does not match saved radio, clearing bonds");
  clearPairedDevices();
}

void Bridge::clearStoredPairedDeviceInfo()
{
  preferences.begin(PREFERENCES_NAMESPACE, false);
  preferences.remove(PREF_RADIO_NAME);
  preferences.remove(PREF_RADIO_ADDRESS);
  preferences.end();
}

void Bridge::clearRemoteDeviceInfo()
{
  remoteName[0] = '\0';
  memset(remoteAddress, 0, ESP_BD_ADDR_LEN);
  connectToPairedDevice = false;
}

void Bridge::clearPairedDevices()
{
  int count = esp_bt_gap_get_bond_device_num();

  clearStoredPairedDeviceInfo();
  clearRemoteDeviceInfo();

  if (!count)
  {
    return;
  }
  if (count > PAIR_MAX_DEVICES)
  {
    count = PAIR_MAX_DEVICES;
  }
  if (esp_bt_gap_get_bond_device_list(&count, pairedDeviceBtAddr) == ESP_OK)
  {
    for (int i = 0; i < count; i++)
    {
      if (esp_bt_gap_remove_bond_device(pairedDeviceBtAddr[i]) == ESP_OK)
      {
        Log.infoln("Removed bond %s", BTAddress(pairedDeviceBtAddr[i]).toString().c_str());
      }
    }
  }
}

bool Bridge::isIcomRadio(BTAdvertisedDevice *device)
{
  if (!device->haveName())
  {
    return false;
  }
  String name = device->getName().c_str();
  return name.startsWith(ICOM_NAME_PREFIX) || name.indexOf("ID-5200") >= 0;
}

void Bridge::setTxLinger(int linger)
{
  unsigned long now = millis();
  if (txLingerUntil < now)
  {
    txLingerUntil = now;
  }
  txLingerUntil += linger;
}

void Bridge::setRxLinger(int linger)
{
  unsigned long now = millis();
  if (rxLingerUntil < now)
  {
    rxLingerUntil = now;
  }
  rxLingerUntil += linger;
}

void Bridge::processExtendedHardwareCommand(extended_hw_cmd_t *cmd)
{
  switch (cmd->action)
  {
  case extended_hw_set_frequency:
    if (useRigControl && btcConnected())
    {
      Log.infoln("QSY request: %l Hz", (long)cmd->data.uint32);
      if (aprsTunePending)
      {
        aprsTunePending = false;
        Log.infoln("App chose the frequency: skipping APRS tune");
      }
      tuneDataBand(cmd->data.uint32);
      sendHeldTx();
    }
    else
    {
      Log.warningln("QSY ignored: rig control %s, radio %s", useRigControl ? "on" : "off",
                    btcConnected() ? "connected" : "not connected");
    }
    break;
  case extended_hw_restore_frequency:
    if (useRigControl && btcConnected())
    {
      if (sessionBaseFreq)
      {
        Log.infoln("Restore QSY: back to %l Hz", (long)sessionBaseFreq);
        tuneDataBand(sessionBaseFreq);
      }
      else
      {
        Log.infoln("Restore QSY: back to original frequency");
        restoreOriginal(true);
      }
    }
    break;
  case extended_hw_set_baud_rate:
    Log.infoln("Baud rate request ignored: set 1200/9600 in MENU > KISS > KISS Set > Data Speed");
    break;
  case extended_hw_start_scan:
    autoPair = false;
    btcStateMachine.transitionTo(btcDiscoveryState);
    break;
  case extended_hw_stop_scan:
    btcStateMachine.transitionTo(btcDisconnectedState);
    break;
  case extended_hw_pair_with_device:
  {
    btSerial.disconnect();
    clearPairedDevices();

    btDeviceList = btSerial.getScanResults();
    for (int i = 0; btDeviceList && i < btDeviceList->getCount(); i++)
    {
      BTAdvertisedDevice *device = btDeviceList->getDevice(i);
      if (device->getAddress().equals(BTAddress(cmd->data.bytes)))
      {
        Log.infoln("Pairing with %s %s", device->getName().c_str(), device->getAddress().toString().c_str());
        memcpy(remoteAddress, device->getAddress().getNative(), sizeof(esp_bd_addr_t));
        strncpy(remoteName, device->getName().c_str(), MAX_BTC_DEVICE_NAME_LEN - 1);
        remoteName[MAX_BTC_DEVICE_NAME_LEN - 1] = '\0';
        connectToPairedDevice = true;
        btcStateMachine.immediateTransitionTo(btcDisconnectedState);
        break;
      }
    }
    break;
  }
  case extended_hw_clear_paired_device:
    btSerial.disconnect();
    clearPairedDevices();
    break;
  case extended_hw_api_version:
    reply16(EXTENDED_HW_CMD_API_VERSION, API_VERSION);
    break;
  case extended_hw_firmware_version:
  {
    String version = String(FIRMWARE_VERSION_MAJOR) + "." + String(FIRMWARE_VERSION_MINOR) + "." + String(FIRMWARE_VERSION_PATCH);
    reply(EXTENDED_HW_CMD_FIRMWARE_VERSION, (uint8_t *)version.c_str(), version.length());
    break;
  }
  case extended_hw_capabilities:
    reply16(EXTENDED_HW_CMD_CAPABILITIES, (useRigControl ? CAP_RIG_CTRL : 0) | CAP_FIRMWARE_VERSION);
    break;
  case extended_hw_get_paired_device:
  {
    found_device_t paired;
    paired.connected = btcConnected() ? 0x01 : 0x00;
    memcpy(paired.address, remoteAddress, sizeof(esp_bd_addr_t));
    strncpy(paired.name, remoteName, sizeof(paired.name) - 1);
    paired.name[sizeof(paired.name) - 1] = '\0';
    reply(EXTENDED_HW_CMD_GET_PAIRED_DEVICE, reinterpret_cast<uint8_t *>(&paired), 1 + sizeof(esp_bd_addr_t) + strlen(paired.name));
    break;
  }
  case extended_hw_set_rig_ctrl:
    useRigControl = cmd->data.uint8 != 0x00;
    Log.infoln("Rig control %s", useRigControl ? "on" : "off");
    preferences.begin(PREFERENCES_NAMESPACE, false);
    preferences.putBool(PREF_RIG_CTRL, useRigControl);
    preferences.end();
    break;
  case extended_hw_factory_reset:
    factoryReset();
    break;
  default:
    Log.errorln("Unknown extended hardware command");
    break;
  }
}

void Bridge::reply16(uint8_t cmd, uint16_t data)
{
  uint8_t buffer[4] = {CMD_HARDWARE, cmd, uint8_t((data >> 8) & 0xFF), uint8_t(data & 0xFF)};
  reply(buffer, 4);
}

void Bridge::reply(uint8_t cmd, uint8_t *data, size_t size)
{
  uint8_t buffer[size + 2];
  buffer[0] = CMD_HARDWARE;
  buffer[1] = cmd;
  memcpy(buffer + 2, data, size);
  reply(buffer, size + 2);
}

void Bridge::reply(uint8_t *response, size_t size)
{
  uint8_t buffer[size * 2 + 2];
  size_t bufferSize = sizeof(buffer);

  if (kissInterceptor.escape(response, size, buffer, &bufferSize))
  {
    pRx->setValue(buffer, bufferSize);
    pRx->notify();
  }
  else
  {
    Log.errorln("Failed to escape response");
  }
}

/*
  BLEServerCallbacks
*/
void Bridge::onConnect(BLEServer *pServer, esp_ble_gatts_cb_param_t *param)
{
  esp_ble_conn_update_params_t conn_params = {};
  memcpy(conn_params.bda, param->connect.remote_bda, sizeof(esp_bd_addr_t));
  conn_params.latency = 0;
  conn_params.max_int = 32;  // x1.25ms = 40ms
  conn_params.min_int = 16;  // x1.25ms = 20ms
  conn_params.timeout = 500; // x10ms = 5s
  esp_ble_gap_update_conn_params(&conn_params);

  bleStateMachine.transitionTo(bleConnectedState);
}

void Bridge::onDisconnect(BLEServer *pServer)
{
  mtuSize = 23;
  bleStateMachine.transitionTo(bleDisconnectedState);
}

void Bridge::onMtuChanged(BLEServer *pServer, esp_ble_gatts_cb_param_t *param)
{
  mtuSize = param->mtu.mtu;
  Log.infoln("BLE MTU: %d", mtuSize);
}

/*
  BLECharacteristicCallbacks
*/
void Bridge::onWrite(BLECharacteristic *pCharacteristic)
{
  size_t len = pCharacteristic->getLength();
  if (len == 0)
  {
    return;
  }

  if (appWriteLogCount < 20)
  {
    appWriteLogCount++;
    uint8_t *d = pCharacteristic->getData();
    char hex[3 * 48 + 1] = {0};
    size_t n = len < 48 ? len : 48;
    for (size_t i = 0; i < n; i++)
    {
      sprintf(&hex[3 * i], "%02X ", d[i]);
    }
    Log.infoln("APP > +%l ms, %d bytes: %s%s", (long)(millis() - appConnectedAt), len, hex, len > 48 ? "..." : "");
  }

  extended_hw_cmd_t cmd;
  if (kissInterceptor.extractExtendedHardwareCommand(pCharacteristic->getData(), len, &cmd))
  {
    cmdQueue.enqueue(cmd);
  }
  else if (btcStateMachine.isInState(btcConnectedState))
  {
    if (aprsTunePending)
    {
      // Radio not tuned yet: hold the data until it is
      if (heldTxLen + len <= sizeof(heldTx))
      {
        memcpy(heldTx + heldTxLen, pCharacteristic->getData(), len);
        heldTxLen += len;
      }
      return;
    }
    if (rigBusy || processingCmdQueue || !cmdQueue.isEmpty())
    {
      Log.traceln("BLE: dropping data while retuning radio");
      return;
    }
    Log.traceln("BLE > BTC: %i", len);
    btSerial.write(pCharacteristic->getData(), len);
    setTxLinger(BYTE_TRANSMIT_TIME * len);
  }
}

void Bridge::onRead(BLECharacteristic *pCharacteristic) {}

/*
  Bluetooth Classic callbacks
*/
void Bridge::onBTConfirmRequestCallback(uint32_t numVal)
{
  Log.infoln("Pairing confirm code: %l (accept on radio if prompted)", numVal);
  btSerial.confirmReply(true);
}

void Bridge::onBTAuthCompleteCallback(boolean success)
{
  if (success)
  {
    Log.infoln("Pairing success with %s", remoteName);
    preferences.begin(PREFERENCES_NAMESPACE, false);
    preferences.putString(PREF_RADIO_NAME, remoteName);
    preferences.putBytes(PREF_RADIO_ADDRESS, remoteAddress, ESP_BD_ADDR_LEN);
    preferences.end();
  }
  else
  {
    Log.warningln("Pairing failed");
  }
}

/*
  Bluetooth Classic states
*/
void Bridge::btcDisconnectedEnter()
{
  Log.infoln("BTC: disconnected");
  if (connectToPairedDevice)
  {
    Log.infoln("BTC: connecting to %s at %s", remoteName, BTAddress(remoteAddress).toString().c_str());
    btSerial.disconnect();
    // BluetoothSerial::connect blocks; run it in its own task.
    xTaskCreate(connectToBluetooth, "connectBT", 4096, (void *)remoteAddress, 1, NULL);
  }
}

void Bridge::btcDisconnectedUpdate()
{
  if (btSerial.connected())
  {
    btcStateMachine.transitionTo(btcConnectedState);
  }
  else if (btcStateMachine.timeInCurrentState() > RETRY_BTC_CONNECT_INTERVAL)
  {
    btcStateMachine.immediateTransitionTo(btcDisconnectedState);
  }
}

void Bridge::btcDisconnectedExit() {}

void Bridge::btcConnectedEnter()
{
  Log.infoln("BTC: connected to radio");
  clearAllPendingBTCData();
}

void Bridge::btcConnectedUpdate()
{
  if (!btSerial.connected())
  {
    btcStateMachine.transitionTo(btcDisconnectedState);
  }
}

void Bridge::btcConnectedExit()
{
  // Radio link lost mid-session: keep saved original state so it can be
  // restored if the radio comes back before the app disconnects.
  sessionActive = false;
}

void Bridge::btcDiscoveryEnter()
{
  Log.infoln("BTC: discovery (put the ID-5200 in MENU > SET > Bluetooth Set > Pairing Reception)");
  btSerial.disconnect();

  btDeviceList = btSerial.getScanResults();
  bool started = btSerial.discoverAsync([this](BTAdvertisedDevice *pDevice) {
    Log.infoln("Found device: %s", pDevice->toString().c_str());
    if (!isIcomRadio(pDevice))
    {
      return;
    }

    if (autoPair)
    {
      // Runs on the BT stack task: hand the work to the main loop via the queue.
      autoPair = false;
      extended_hw_cmd_t cmd;
      cmd.action = extended_hw_pair_with_device;
      memcpy(cmd.data.bytes, pDevice->getAddress().getNative(), ESP_BD_ADDR_LEN);
      cmdQueue.enqueue(cmd);
      return;
    }

    // Configurator-driven pairing: report the radio to the app.
    found_device_t found;
    found.connected = 0x00;
    memcpy(found.address, pDevice->getAddress().getNative(), sizeof(esp_bd_addr_t));
    strncpy(found.name, pDevice->getName().c_str(), sizeof(found.name) - 1);
    found.name[sizeof(found.name) - 1] = '\0';
    reply(EXTENDED_HW_CMD_FOUND_DEVICE, reinterpret_cast<uint8_t *>(&found), 1 + sizeof(esp_bd_addr_t) + strlen(found.name));
  });

  if (!started)
  {
    Log.errorln("BTC: failed to start scan");
  }
}

void Bridge::btcDiscoveryUpdate()
{
  // The ESP32 inquiry stops on its own after ~60 s. While auto-pairing, keep
  // rescanning until the radio is put in Pairing Reception.
  if (autoPair && btcStateMachine.timeInCurrentState() > AUTO_PAIR_RESCAN_INTERVAL)
  {
    Log.infoln("BTC: no Icom radio found yet, rescanning");
    btcStateMachine.immediateTransitionTo(btcDiscoveryState);
  }
}

void Bridge::btcDiscoveryExit()
{
  btSerial.discoverAsyncStop();
  delay(500); // let the scan settle so device names come through
}

/*
  BLE states
*/
void Bridge::bleDisconnectedEnter()
{
  Log.infoln("BLE: disconnected");
  startAdvertisingBLE();
}

void Bridge::bleDisconnectedUpdate() {}
void Bridge::bleDisconnectedExit() { stopAdvertisingBLE(); }

void Bridge::bleConnectedEnter()
{
  Log.infoln("BLE: app connected");
  appWriteLogCount = 0;
  appConnectedAt = millis();
  clearAllPendingBTCData();
}

void Bridge::bleConnectedUpdate() {}

void Bridge::bleConnectedExit()
{
  endSession();
}

/*
  Rig control (Icom CI-V over the same SPP link)
*/
bool Bridge::leaveKISSIfNeeded()
{
  if (civ.isKISSMode())
  {
    Log.infoln("CI-V: leaving KISS");
    return civ.exitKISS();
  }
  return true;
}

void Bridge::startSession()
{
  if (!useRigControl)
  {
    return;
  }
  rigBusy = true;
  originalKISS = civ.isKISSMode();
  Log.infoln("Session start (KISS was %s)", originalKISS ? "on" : "off");
  rigBusy = false;

  if (APRS_FREQUENCY_HZ)
  {
    // Give the app a moment to ask for its own frequency (RadioMail does)
    aprsTunePending = true;
    aprsTuneDueAt = millis() + APRS_TUNE_DELAY_MS;
    heldTxLen = 0;
    Log.infoln("Watching the app for up to %d ms: APRS or packet?", APRS_TUNE_DELAY_MS);
  }
  else if (!originalKISS)
  {
    rigBusy = true;
    if (!civ.setKISS(true))
    {
      Log.errorln("Could not turn KISS on (data band must be FM)");
    }
    clearAllPendingBTCData();
    rigBusy = false;
  }
}

void Bridge::endSession()
{
  if (sessionActive && btcConnected() && useRigControl && haveOriginal)
  {
    Log.infoln("Session end: restoring radio");
    restoreOriginal(originalKISS);
  }
  else if (sessionActive && btcConnected() && packetKISSOn)
  {
    Log.infoln("Session end: turning KISS back off");
    rigBusy = true;
    civ.exitKISS();
    rigBusy = false;
  }
  packetKISSOn = false;
  sessionActive = false;
  haveOriginal = false;
  sessionBaseFreq = 0;
  aprsTunePending = false;
  heldTxLen = 0;
}

void Bridge::tuneAPRSNow(const char *why)
{
  aprsTunePending = false;
  Log.infoln("APRS: tuning %l Hz (%s)", (long)APRS_FREQUENCY_HZ, why);
  sessionBaseFreq = APRS_FREQUENCY_HZ;
  tuneDataBand(APRS_FREQUENCY_HZ);
  sendHeldTx();
}

/*
  Decide what kind of app this is from the first KISS frame it sent.
  Returns 1 for APRS (UI frame), 2 for a packet app (KISS parameter frame or
  connected-mode AX.25 frame), 0 if the first frame is not complete yet.
*/
int Bridge::classifyHeldTx()
{
  size_t n = heldTxLen;
  size_t i = 0;
  while (i < n && heldTx[i] == 0xC0)
  {
    i++; // skip leading FENDs
  }
  size_t start = i;
  while (i < n && heldTx[i] != 0xC0)
  {
    i++;
  }
  if (i >= n || i == start)
  {
    return 0; // no complete frame yet
  }
  uint8_t kissCmd = heldTx[start] & 0x0F;
  if (kissCmd != 0x00)
  {
    Log.infoln("App's first frame: KISS parameter %X", kissCmd);
    return 2;
  }
  // AX.25: address fields end with a byte whose low bit is set; control follows
  for (size_t j = start + 1; j < i; j++)
  {
    if (heldTx[j] & 0x01)
    {
      if (j + 1 >= i)
      {
        break;
      }
      uint8_t control = heldTx[j + 1] & ~0x10; // ignore poll/final bit
      Log.infoln("App's first frame: AX.25 control %X", heldTx[j + 1]);
      return control == 0x03 ? 1 : 2;
    }
  }
  Log.infoln("App's first frame: unrecognised, treating as packet app");
  return 2;
}

void Bridge::startPacketSession(const char *why)
{
  aprsTunePending = false;
  Log.infoln("Packet app (%s): leaving the frequency alone", why);
  if (!originalKISS)
  {
    rigBusy = true;
    if (civ.setKISS(true))
    {
      packetKISSOn = true;
      Log.infoln("KISS on");
    }
    else
    {
      Log.errorln("Could not turn KISS on (data band must be FM)");
    }
    clearAllPendingBTCData();
    rigBusy = false;
  }
  sendHeldTx();
}

void Bridge::sendHeldTx()
{
  if (heldTxLen > 0 && btcConnected())
  {
    Log.infoln("Sending %d held bytes from the app", heldTxLen);
    btSerial.write(heldTx, heldTxLen);
    setTxLinger(BYTE_TRANSMIT_TIME * heldTxLen);
  }
  heldTxLen = 0;
}

/*
  Tune the KISS data band to hz in FM and leave the radio in KISS.
  The first call in a session saves the band's original frequency/mode.
  The MAIN band is put back the way it was.
*/
bool Bridge::tuneDataBand(uint32_t hz)
{
  rigBusy = true;
  bool ok = leaveKISSIfNeeded();

  icom_band_t mainBand = bandUnknown;
  if (ok && !civ.getMainBand(&mainBand))
  {
    mainBand = bandUnknown;
  }
  if (ok && mainBand != KISS_DATA_BAND)
  {
    ok = civ.selectBand(KISS_DATA_BAND);
  }

  if (ok && !haveOriginal)
  {
    haveOriginal = saveBandState(&original);
  }

  if (ok)
  {
    // Clean simplex FM, no tone/DTCS, on whatever channel (MR or VFO) is selected
    icom_mode_t fm;
    fm.mode = 0x05;
    fm.filter = 0x01;
    civ.setMode(fm);
    ok = civ.setFrequency(hz);
    civ.setSimplex();
    const uint8_t toneFuncCmd[] = {0x16, 0x5D};
    civ_raw_t toneOff;
    toneOff.data[0] = 0x00;
    toneOff.len = 1;
    civ.writeRaw(toneFuncCmd, sizeof(toneFuncCmd), toneOff);

    uint8_t duplex = 0;
    civ_raw_t tone;
    civ.getDuplex(&duplex);
    civ.readRaw(toneFuncCmd, sizeof(toneFuncCmd), &tone);
    Log.infoln("Data band -> %l Hz FM, duplex %X, tone %X: %s", (long)hz, duplex, tone.valid() ? tone.data[0] : 0xFF, ok ? "ok" : "FAILED");
  }

  if (mainBand != bandUnknown && mainBand != KISS_DATA_BAND)
  {
    civ.selectBand(mainBand);
  }

  if (!civ.setKISS(true))
  {
    Log.errorln("Could not turn KISS back on");
    ok = false;
  }
  clearAllPendingBTCData();
  rigBusy = false;
  return ok;
}

/*
  Put the data band back to its saved frequency/mode, then set KISS on/off.
*/
bool Bridge::restoreOriginal(bool kissOn)
{
  if (!haveOriginal)
  {
    return false;
  }
  rigBusy = true;
  bool ok = leaveKISSIfNeeded();

  icom_band_t mainBand = bandUnknown;
  if (ok && !civ.getMainBand(&mainBand))
  {
    mainBand = bandUnknown;
  }
  if (ok && mainBand != KISS_DATA_BAND)
  {
    ok = civ.selectBand(KISS_DATA_BAND);
  }
  if (ok)
  {
    writeBandState(original);
    uint32_t now = 0;
    ok = civ.getFrequency(&now) && now == original.freq;
    Log.infoln("Data band restored to %l Hz: %s", (long)original.freq, ok ? "ok" : "FAILED");
  }
  if (mainBand != bandUnknown && mainBand != KISS_DATA_BAND)
  {
    civ.selectBand(mainBand);
  }
  if (kissOn)
  {
    civ.setKISS(true);
  }
  clearAllPendingBTCData();
  haveOriginal = false;
  rigBusy = false;
  return ok;
}

static const uint8_t CMD_OFFSET_R[] = {0x0C};
static const uint8_t CMD_OFFSET_W[] = {0x0D};
static const uint8_t CMD_TONE_FUNC[] = {0x16, 0x5D};
static const uint8_t CMD_RPT_TONE[] = {0x1B, 0x00};
static const uint8_t CMD_TSQL_TONE[] = {0x1B, 0x01};
static const uint8_t CMD_DTCS[] = {0x1B, 0x02};

bool Bridge::saveBandState(BandState *st)
{
  bool ok = civ.getFrequency(&st->freq) && civ.getMode(&st->mode);
  civ.getDuplex(&st->duplex);
  civ.readRaw(CMD_OFFSET_R, sizeof(CMD_OFFSET_R), &st->offset);
  civ.readRaw(CMD_TONE_FUNC, sizeof(CMD_TONE_FUNC), &st->toneFunc);
  civ.readRaw(CMD_RPT_TONE, sizeof(CMD_RPT_TONE), &st->rptTone);
  civ.readRaw(CMD_TSQL_TONE, sizeof(CMD_TSQL_TONE), &st->tsqlTone);
  civ.readRaw(CMD_DTCS, sizeof(CMD_DTCS), &st->dtcs);
  if (ok)
  {
    Log.infoln("Saved data band: %l Hz, mode %X/%X, duplex %X, tone %X",
               (long)st->freq, st->mode.mode, st->mode.filter, st->duplex,
               st->toneFunc.valid() ? st->toneFunc.data[0] : 0xFF);
  }
  return ok;
}

void Bridge::writeBandState(const BandState &st)
{
  // Frequency and mode first, then duplex/offset, then tones; tone function last
  civ.setFrequency(st.freq);
  if (st.mode.valid())
  {
    civ.setMode(st.mode);
  }
  if (st.offset.valid())
  {
    civ.writeRaw(CMD_OFFSET_W, sizeof(CMD_OFFSET_W), st.offset);
  }
  civ.setDuplex(st.duplex);
  civ.writeRaw(CMD_RPT_TONE, sizeof(CMD_RPT_TONE), st.rptTone);
  civ.writeRaw(CMD_TSQL_TONE, sizeof(CMD_TSQL_TONE), st.tsqlTone);
  civ.writeRaw(CMD_DTCS, sizeof(CMD_DTCS), st.dtcs);
  civ.writeRaw(CMD_TONE_FUNC, sizeof(CMD_TONE_FUNC), st.toneFunc);
}
