#pragma once
#ifndef BRIDGE_H
#define BRIDGE_H

/*
  ID-5200 Link: BLE (iPhone) <-> Bluetooth Classic SPP (Icom ID-5200) KISS bridge.
  Derived from B.B. Link (c) 2024 Island Magic Co., GPLv3.
*/

#include "BluetoothSerial.h"
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <ArduinoQueue.h>

#include "FiniteStateMachine.h"
#include "KISSInterceptor.h"
#include "IcomCIV.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error Bluetooth is not enabled! Please run `make menuconfig` to and enable it
#endif

const uint16_t API_VERSION = 0x0100; // Same extended-command API as B.B. Link
const char PREFERENCES_NAMESPACE[] = "id5200-link";

const uint16_t CAP_RIG_CTRL = 0x0010;          // Advertised when rig control is enabled
const uint16_t CAP_FIRMWARE_VERSION = 0x0800;

// Icom radios advertise as "ICOM BT(ID-5200)". Match on this prefix during discovery.
#define ICOM_NAME_PREFIX "ICOM BT"

// Rig control: the KISS data band (MENU > KISS > KISS Set > Data Band) can't be
// read over CI-V, so it is fixed here.
#define KISS_DATA_BAND bandB
// When an app connects, tune the data band here (FM) and turn KISS on.
// On disconnect the band's original frequency/mode is restored. 0 = don't.
#define APRS_FREQUENCY_HZ 144390000UL
// After an app connects, the adapter watches what it sends first:
// - KISS parameter frames or a connected-mode AX.25 frame (RadioMail): a packet
//   app; the frequency is left alone.
// - An APRS (UI) frame, or nothing for this long (APRSSwift): tune APRS.
#define APRS_TUNE_DELAY_MS 6000

DECLARE_STATE(BLEState);
DECLARE_STATE(BTCState);

#define PAIR_MAX_DEVICES 10
#define MAX_BTC_DEVICE_NAME_LEN 248

class Bridge : public BLECharacteristicCallbacks, public BLEServerCallbacks
{
public:
  Bridge(String adapterName);
  bool init();
  void perform();
  bool isReady();
  bool btcConnected();
  bool btcDiscovery();
  bool isTx();
  bool isRx();
  void clearPairedDevices();
  void disconnect();
  void factoryReset();
  BLEServer *getBLEServer();
  void sendRaw(const uint8_t *data, size_t len); // debug: write bytes straight to the radio
  String getAdapterName();

  BluetoothSerial btSerial;

private:
  String adapterName;
  BTScanResults *btDeviceList;
  BLEServer *pBLEServer;

  BLECharacteristic *pTx;
  BLECharacteristic *pRx;
  uint16_t mtuSize = 23;

  KISSInterceptor kissInterceptor = KISSInterceptor();
  IcomCIV civ = IcomCIV(btSerial);

  // Rig control state
  bool useRigControl = true;
  volatile bool rigBusy = false;   // drop app data while retuning
  bool sessionActive = false;      // app + radio both connected and session set up
  bool haveOriginal = false;       // original data-band state saved
  // Everything on the data band that affects TX, saved at session start.
  // Works in MR or VFO mode (the ID-5200 has no CI-V command to switch back
  // to MR, so the adapter never changes VFO/MR; it edits the current channel's
  // working settings and writes them back afterwards).
  struct BandState
  {
    uint32_t freq = 0;
    icom_mode_t mode;
    uint8_t duplex = 0;  // 0x10 simplex, 0x11 DUP-, 0x12 DUP+
    civ_raw_t offset;    // 0C / 0D
    civ_raw_t toneFunc;  // 16 5D
    civ_raw_t rptTone;   // 1B 00
    civ_raw_t tsqlTone;  // 1B 01
    civ_raw_t dtcs;      // 1B 02
  } original;
  bool saveBandState(BandState *st);
  void writeBandState(const BandState &st);
  bool originalKISS = false;
  uint32_t sessionBaseFreq = 0;    // frequency to return to after a RadioMail QSY
  bool aprsTunePending = false;    // app type not decided yet (APRS or packet)
  unsigned long aprsTuneDueAt = 0;
  // KISS data the app sent before the radio was tuned, sent once it is
  uint8_t heldTx[512];
  volatile size_t heldTxLen = 0;
  // Debug: log the first messages an app sends after connecting
  int appWriteLogCount = 0;
  unsigned long appConnectedAt = 0;
  void tuneAPRSNow(const char *why);
  bool packetKISSOn = false;       // KISS turned on for a packet app (turn off at end)
  void startPacketSession(const char *why);
  int classifyHeldTx();            // 1 APRS, 2 packet app, 0 need more data
  void sendHeldTx();

  void startSession();
  void endSession();
  bool tuneDataBand(uint32_t hz);
  bool restoreOriginal(bool kissOn);
  bool leaveKISSIfNeeded();

  BLEState bleDisconnectedState;
  BLEState bleConnectedState;
  FSMT<BLEState> bleStateMachine;
  BTCState btcDisconnectedState;
  BTCState btcConnectedState;
  BTCState btcDiscoveryState;
  FSMT<BTCState> btcStateMachine;
  unsigned long txLingerUntil = 0;
  unsigned long rxLingerUntil = 0;

  uint8_t pairedDeviceBtAddr[PAIR_MAX_DEVICES][ESP_BD_ADDR_LEN];
  uint8_t remoteAddress[ESP_BD_ADDR_LEN];
  char remoteName[MAX_BTC_DEVICE_NAME_LEN];
  volatile bool connectToPairedDevice = false;
  volatile bool autoPair = false; // Pair with the first Icom radio seen (used when nothing is paired yet)

  Preferences preferences;
  ArduinoQueue<extended_hw_cmd_t> cmdQueue;
  bool processingCmdQueue = false;

  bool initBTC();
  bool initBLE();
  void startAdvertisingBLE();
  void stopAdvertisingBLE();
  void clearAllPendingBTCData();
  void setTxLinger(int linger);
  void setRxLinger(int linger);
  void lookUpLastPairedDevice();
  void processExtendedHardwareCommand(extended_hw_cmd_t *cmd);
  void clearStoredPairedDeviceInfo();
  void clearRemoteDeviceInfo();
  static bool isIcomRadio(BTAdvertisedDevice *device);

  void reply16(uint8_t cmd, uint16_t data);
  void reply(uint8_t cmd, uint8_t *data, size_t size);
  void reply(uint8_t *response, size_t size);

  void onRead(BLECharacteristic *pCharacteristic);
  void onWrite(BLECharacteristic *pCharacteristic);

  void onBTConfirmRequestCallback(uint32_t numVal);
  void onBTAuthCompleteCallback(bool success);

  void onMtuChanged(BLEServer *pServer, esp_ble_gatts_cb_param_t *param);
  void onConnect(BLEServer *pServer, esp_ble_gatts_cb_param_t *param);
  void onDisconnect(BLEServer *pServer);

  void bleDisconnectedEnter();
  void bleDisconnectedUpdate();
  void bleDisconnectedExit();
  void bleConnectedEnter();
  void bleConnectedUpdate();
  void bleConnectedExit();

  void btcDisconnectedEnter();
  void btcDisconnectedUpdate();
  void btcDisconnectedExit();
  void btcConnectedEnter();
  void btcConnectedUpdate();
  void btcConnectedExit();
  void btcDiscoveryEnter();
  void btcDiscoveryUpdate();
  void btcDiscoveryExit();
};

#endif
