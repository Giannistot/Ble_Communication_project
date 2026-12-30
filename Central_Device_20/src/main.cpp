#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include "host/ble_gap.h"
#include "os/os_mbuf.h"

#define SERVICE_UUID            "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
#define CHARACTERISTIC_UUID     "54bbb94b-b2e8-44b4-82cf-94bf26d02f9d"
#define ACK_CHARACTERISTIC_UUID "11111111-2222-3333-4444-555555555555"

// Maximum buffer size (supports any DATA_SIZE on Peripheral up to 512 bytes)
#define MAX_BUFFER_SIZE_BYTES 512

// PHY level -> 1: 1M (1Mbps), 2: 2M (2Mbps), 3: Coded S=2 (500kbps), 4: Coded S=8 (125kbps)
#define PHY_LEVEL 2

// Connection interval in units of 1.25ms (e.g., 80 = 100ms, 24 = 30ms, 12 = 15ms)
#define CONN_INTERVAL 24

static const NimBLEAdvertisedDevice* advDevice = nullptr;
static NimBLEClient* pClient                   = nullptr;
NimBLERemoteCharacteristic* pAckChr            = nullptr;

// Shared state between NimBLE callbacks and loop()
static std::atomic<bool> doConnect(false);
static std::atomic<bool> isConnected(false);

uint8_t buffer_data[MAX_BUFFER_SIZE_BYTES];

std::atomic<uint32_t> buffer_data_length(0);
std::atomic<uint32_t> packets_per_sec(0);
std::atomic<uint32_t> total_packet_loss(0);
std::atomic<uint32_t> packet_loss_per_sec(0);

// Accessed only in notifyCallback (initialized in connectToServer before subscribe)
uint32_t expected_packet_id = 1;

// Accessed only in loop()
float throughput_kps                = 0.0f;
unsigned long last_time             = 0;
unsigned long current_time          = 0;
unsigned long connection_start_time = 0;

//***************** Callbacks **********************
class MyclientCallbacks : public NimBLEClientCallbacks {
  void onConnect(NimBLEClient* pClient) override {
    Serial.println(">>> Client is connected to Server");

    uint16_t conn_id = pClient->getConnHandle();
    int rc = -1;
    switch (PHY_LEVEL) {
      case 1:
        rc = ble_gap_set_prefered_le_phy(conn_id, BLE_HCI_LE_PHY_1M_PREF_MASK, BLE_HCI_LE_PHY_1M_PREF_MASK, 0);
        Serial.println(">>> Requesting 1M PHY...");
        break;
      case 2:
        rc = ble_gap_set_prefered_le_phy(conn_id, BLE_HCI_LE_PHY_2M_PREF_MASK, BLE_HCI_LE_PHY_2M_PREF_MASK, 0);
        Serial.println(">>> Requesting 2M PHY...");
        break;
      case 3:
        rc = ble_gap_set_prefered_le_phy(conn_id, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_S2);
        Serial.println(">>> Requesting Coded PHY (S=2)...");
        break;
      case 4:
        rc = ble_gap_set_prefered_le_phy(conn_id, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_S8);
        Serial.println(">>> Requesting Coded PHY (S=8)...");
        break;
    }

    if (rc == 0) {
      Serial.println(">>> PHY change request sent successfully.");
    } else {
      Serial.printf(">>> Failed to send PHY request. Error code: %d\n", rc);
    }
  }

  void onDisconnect(NimBLEClient* pClient, int reason) override {
    Serial.printf(">>> Disconnected. Reason code: %d\n", reason);
    isConnected.store(false);
  }

  void onPhyUpdate(NimBLEClient* pClient, uint8_t txPhy, uint8_t rxPhy) override {
    Serial.printf(">>> [CENTRAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
  }

  void onPassKeyEntry(NimBLEConnInfo& connInfo) override {
    Serial.print("Server passkey entry\n");
    NimBLEDevice::injectPassKey(connInfo, 123456);
  }

  void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
    if (connInfo.isEncrypted()) {
      Serial.println("Encryption succeeded! The connection is secure.");
    } else {
      Serial.println("Encryption failed!");
    }
  }
};

class MyScanCallbacks : public NimBLEScanCallbacks {
  void onResult(const NimBLEAdvertisedDevice* AdvertisedDevice) override {
    if (AdvertisedDevice->isAdvertisingService(NimBLEUUID(SERVICE_UUID))) {
      Serial.println("Service has found.");
      Serial.print("Server found with MAC: ");
      Serial.println(AdvertisedDevice->getAddress().toString().c_str());

      NimBLEDevice::getScan()->stop();
      advDevice = AdvertisedDevice;
      doConnect.store(true);
    }
  }
} scanCallbacks;

// Callback λήψης Notification από τον Peripheral
void notifyCallback(NimBLERemoteCharacteristic* pRemoteCharacteristic, uint8_t* pData, size_t length, bool isNotify) {
  if (length >= sizeof(uint32_t) && length <= sizeof(buffer_data)) {
    memcpy(buffer_data, pData, length);
    buffer_data_length.fetch_add((uint32_t)(length - sizeof(uint32_t)));
    packets_per_sec.fetch_add(1);
  }

  if (pAckChr != nullptr && length >= sizeof(uint32_t)) {
    uint32_t received_id;
    memcpy(&received_id, pData, sizeof(uint32_t));

    // Application-Layer Packet Loss (gaps in sequence numbers)
    if (received_id > expected_packet_id) {
      uint32_t lost = received_id - expected_packet_id;
      packet_loss_per_sec.fetch_add(lost);
      total_packet_loss.fetch_add(lost);
    }
    expected_packet_id = received_id + 1;

    // Send ACK (Write Without Response)
    pAckChr->writeValue((uint8_t*)&received_id, sizeof(uint32_t), false);
  }
}

// Fail-Fast connection setup
bool connectToServer() {
  Serial.println(">>> Starting connection between client and server.");

  // 1) Create or reuse client
  if (pClient == nullptr) {
    pClient = NimBLEDevice::createClient();
    pClient->setClientCallbacks(new MyclientCallbacks());
  }

  // min/max interval in 1.25ms units, latency=0, supervision timeout=500*10ms=5s
  pClient->setConnectionParams(CONN_INTERVAL, CONN_INTERVAL, 0, 500, 160, 158);

  if (!pClient->connect(advDevice)) {
    NimBLEDevice::deleteClient(pClient);
    pClient = nullptr;
    Serial.println("Connection failed and client deleted.");
    return false;
  }
  Serial.println("Connection established successfully.");

  Serial.println("Starting Secure Connection process...");
  pClient->secureConnection();
  pClient->exchangeMTU();

  // 2) Service Discovery
  NimBLERemoteService* pSvc = pClient->getService(SERVICE_UUID);
  if (pSvc == nullptr) {
    Serial.println("Service not found and Client disconnected.");
    pClient->disconnect();
    return false;
  }

  // 3) Characteristic Discovery
  NimBLERemoteCharacteristic* pChr = pSvc->getCharacteristic(CHARACTERISTIC_UUID);
  if (pChr == nullptr) {
    Serial.println("Characteristic not found and Client disconnected.");
    pClient->disconnect();
    return false;
  }

  pAckChr = pSvc->getCharacteristic(ACK_CHARACTERISTIC_UUID);
  if (pAckChr == nullptr) {
    Serial.println("ACK Characteristic not found! (Check Peripheral code)");
  }

  // 4) Subscribe & Application-Layer READY Handshake
  if (pChr->canNotify()) {
    expected_packet_id = 1;
    total_packet_loss.store(0);
    packet_loss_per_sec.store(0);
    buffer_data_length.store(0);
    packets_per_sec.store(0);

    pChr->subscribe(true, notifyCallback);
    Serial.println("Subscribe! Sending READY...");

    if (pAckChr != nullptr) {
      uint32_t ready = 0;
      bool ok = pAckChr->writeValue((uint8_t*)&ready, sizeof(ready), false);
      Serial.printf(">>> READY write ok=%d\n", ok);
    } else {
      Serial.println(">>> pAckChr is NULL, READY not sent");
    }

    last_time = millis();
    connection_start_time = last_time;
  } else {
    Serial.println("Characteristic does not support Notify. Disconnecting...");
    pClient->disconnect();
    return false;
  }

  return true;
}

// void printNimbleRuntimeDiagnostics() {
//   Serial.println("\n===== NIMBLE RUNTIME & CONFIG DIAGNOSTICS =====");

//   // 1. Host macros που είδε ο compiler στο sketch σου
//   #ifdef CONFIG_BT_NIMBLE_MAX_CONNECTIONS
//     Serial.printf("Host Macro  CONFIG_BT_NIMBLE_MAX_CONNECTIONS    = %d\n", CONFIG_BT_NIMBLE_MAX_CONNECTIONS);
//   #endif
//   #ifdef CONFIG_BT_NIMBLE_ACL_BUF_COUNT
//     Serial.printf("Host Macro  CONFIG_BT_NIMBLE_ACL_BUF_COUNT      = %d\n", CONFIG_BT_NIMBLE_ACL_BUF_COUNT);
//   #endif
//   #ifdef CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT
//     Serial.printf("Host Macro  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT = %d\n", CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT);
//   #endif
//   #ifdef CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE
//     Serial.printf("Host Macro  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE  = %d\n", CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE);
//   #endif
//   #ifdef MYNEWT_VAL_MSYS_1_BLOCK_COUNT
//   Serial.printf("Mynewt      MYNEWT_VAL_MSYS_1_BLOCK_COUNT     = %d\n", MYNEWT_VAL_MSYS_1_BLOCK_COUNT);
//   #endif
//   #ifdef CONFIG_BT_NIMBLE_MSYS1_BLOCK_COUNT
//     Serial.printf("Host Macro  CONFIG_BT_NIMBLE_MSYS1_BLOCK_COUNT  = %d\n", CONFIG_BT_NIMBLE_MSYS1_BLOCK_COUNT);
//   #endif
//   #ifdef MYNEWT_VAL_MSYS_2_BLOCK_COUNT
//     Serial.printf("Mynewt      MYNEWT_VAL_MSYS_2_BLOCK_COUNT       = %d\n", MYNEWT_VAL_MSYS_2_BLOCK_COUNT);
//   #endif
//   #ifdef MYNEWT_VAL_MSYS_2_BLOCK_SIZE
//     Serial.printf("Mynewt      MYNEWT_VAL_MSYS_2_BLOCK_SIZE        = %d\n", MYNEWT_VAL_MSYS_2_BLOCK_SIZE);
//   #endif

//     // 2. Controller macros από το προμεταγλωττισμένο sdkconfig.h του ESP32-C6
//   #ifdef CONFIG_BT_LE_MAX_CONNECTIONS
//     Serial.printf("Ctrl Macro  CONFIG_BT_LE_MAX_CONNECTIONS        = %d\n", CONFIG_BT_LE_MAX_CONNECTIONS);
//   #endif
//   #ifdef CONFIG_BT_LE_ACL_BUF_COUNT
//     Serial.printf("Ctrl Macro  CONFIG_BT_LE_ACL_BUF_COUNT          = %d\n", CONFIG_BT_LE_ACL_BUF_COUNT);
//   #endif
//   #ifdef CONFIG_BT_LE_ACL_BUF_SIZE
//     Serial.printf("Ctrl Macro  CONFIG_BT_LE_ACL_BUF_SIZE           = %d\n", CONFIG_BT_LE_ACL_BUF_SIZE);
//   #endif

//   // 3. Η ΠΡΑΓΜΑΤΙΚΗ απόδειξη στη RAM (μετά το NimBLEDevice::init)
//   Serial.printf("Runtime     os_msys_count()    (total blocks)   = %d\n", os_msys_count());
//   Serial.printf("Runtime     os_msys_num_free() (free blocks)    = %d\n", os_msys_num_free());
//   Serial.printf("Runtime     Free Heap                           = %lu bytes\n", (unsigned long)ESP.getFreeHeap());
//   Serial.println("===============================================\n");
// }

void setup() {
  Serial.begin(921600);
  Serial.println("Starting NimBLE Client...");

  NimBLEDevice::init(" ");

  //printNimbleRuntimeDiagnostics();

  NimBLEDevice::setSecurityAuth(false, true, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_ONLY);
  NimBLEDevice::setMTU(517);

  NimBLEScan* pScan = NimBLEDevice::getScan();
  pScan->setScanCallbacks(&scanCallbacks, true);
  pScan->setActiveScan(true);
  pScan->start(0, false);
}

void loop() {
  if (doConnect.exchange(false)) {
    if (connectToServer()) {
      Serial.println("Client is ready and receives data.");
      isConnected.store(true);
    } else {
      Serial.println("Failed to connect, starting scan...");
      NimBLEDevice::getScan()->start(0, true);
    }
  }

  current_time = millis();

  if (isConnected.load()) {
    if (current_time - last_time >= 1000) {
      uint32_t current_buffer_length = buffer_data_length.exchange(0);
      uint32_t current_packets       = packets_per_sec.exchange(0);
      uint32_t current_loss_sec      = packet_loss_per_sec.exchange(0);
      uint32_t current_total_loss    = total_packet_loss.load();
      int      current_rssi          = (pClient != nullptr && pClient->isConnected()) ? pClient->getRssi() : 0;

      throughput_kps = (current_buffer_length * 8.0f) / 1000.0f;
      unsigned long experiment_time = current_time - connection_start_time;

      Serial.printf("Total time: %lu | Packets: %lu | Throughput: %.2f kps | RSSI: %d dBm | App Loss/s: %lu | Total App Loss: %lu\n",
                    experiment_time,
                    (unsigned long)current_packets,
                    throughput_kps,
                    current_rssi,
                    (unsigned long)current_loss_sec,
                    (unsigned long)current_total_loss);

      last_time += 1000;
    }
  }
}