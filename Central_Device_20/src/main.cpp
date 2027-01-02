// =============================================================================
// CENTRAL (device 20) - L2CAP CoC client and data SINK
// =============================================================================
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "host/ble_hs.h"
#include "host/ble_hs_hci.h"

// ----------------------------- Configuration ---------------------------------
#define SERVICE_UUID  "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
#define L2CAP_PSM     192
#define COC_MTU       1024
#define PHY_LEVEL     1     // 1: 1M, 2: 2M, 3: Coded S=2, 4: Coded S=8
#define CONN_INTERVAL 80   // Number * 1.25 ms
#define ECHO_EVERY    1    // 0 = echo disabled

// ------------------------ Private receive buffer pool ------------------------
#define COC_BUF_COUNT     16
#define COC_MBUF_BLOCK_SZ (COC_MTU + 64)

static os_membuf_t         coc_sdu_mem[OS_MEMPOOL_SIZE(COC_BUF_COUNT, COC_MBUF_BLOCK_SZ)];
static struct os_mempool   coc_sdu_mempool;
static struct os_mbuf_pool coc_sdu_mbuf_pool;

// ------------------------------ Connection state -----------------------------
static const NimBLEAdvertisedDevice* advDevice = nullptr;
static NimBLEClient* pClient = nullptr;

static std::atomic<bool>                   doConnect{false};
static std::atomic<bool>                   resetTimers{false};
static std::atomic<struct ble_l2cap_chan*> g_chan{nullptr};
//static std::atomic<uint32_t>               unstallSeq{0};
//static SemaphoreHandle_t                   txUnstalledSem = nullptr;

// ------------------------------ Measurement state ----------------------------
static std::atomic<uint32_t> buffer_data_length{0};
static std::atomic<uint32_t> rx_packets{0};
static std::atomic<uint32_t> total_packet_loss{0};
static std::atomic<uint32_t> packet_loss_per_sec{0};
static uint32_t              expected_packet_id = 1;

static QueueHandle_t echoQueue = nullptr;
unsigned long last_time = 0;
unsigned long connection_start_time = 0;

static void initCocMemoryPool() {
    int rc = os_mempool_init(&coc_sdu_mempool, COC_BUF_COUNT, COC_MBUF_BLOCK_SZ, coc_sdu_mem, "coc_sdu_pool");
    if (rc != 0) Serial.printf(">>> os_mempool_init error: %d\n", rc);
    rc = os_mbuf_pool_init(&coc_sdu_mbuf_pool, &coc_sdu_mempool, COC_MBUF_BLOCK_SZ, COC_BUF_COUNT);
    if (rc != 0) Serial.printf(">>> os_mbuf_pool_init error: %d\n", rc);
}

// ------------------------- L2CAP event handler (host task) -------------------
static int l2capClientEventCb(struct ble_l2cap_event* event, void* arg) {
    switch (event->type) {
        case BLE_L2CAP_EVENT_COC_CONNECTED: {
            if (event->connect.status != 0) {
                Serial.printf(">>> CoC connect failed, status: %d\n", event->connect.status);
                return 0;
            }
            struct ble_l2cap_chan_info info;
            //ble_l2cap_get_chan_info(event->connect.chan, &info);
            // Serial.printf(">>> CoC channel up! Our MTU: %u | Peer MTU: %u. Waiting for data...\n",
            //               info.our_l2cap_mtu, info.peer_l2cap_mtu);
            //----------print the total credits------------
            if (event->connect.status == 0) {
                struct ble_l2cap_chan_info info;
                if (ble_l2cap_get_chan_info(event->connect.chan, &info) == 0) {
                    uint16_t mps = MYNEWT_VAL_BLE_L2CAP_COC_MPS;
                    uint16_t tx_credits = (info.peer_coc_mtu + mps - 1) / mps;
                    uint16_t rx_credits = (info.our_coc_mtu + mps - 1) / mps;
                    Serial.printf("L2CAP Connected -> MPS: %u | Peer MTU: %u -> TX Credits: %u | Our MTU: %u -> RX Credits: %u\n",
                                mps, info.peer_coc_mtu, tx_credits, info.our_coc_mtu, rx_credits);
                }
            }

            expected_packet_id = 1;
            buffer_data_length.store(0);
            rx_packets.store(0);
            packet_loss_per_sec.store(0);
            total_packet_loss.store(0);
            if (echoQueue) xQueueReset(echoQueue);

            g_chan.store(event->connect.chan);
            resetTimers.store(true);
            //xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DATA_RECEIVED: {
            struct os_mbuf* rx = event->receive.sdu_rx;
            uint16_t length = OS_MBUF_PKTLEN(rx);

            if (length >= sizeof(uint32_t)) {
                uint32_t received_id = 0;
                os_mbuf_copydata(rx, 0, sizeof(uint32_t), &received_id);

                buffer_data_length.fetch_add(length - sizeof(uint32_t));
                rx_packets.fetch_add(1);

                if (received_id > expected_packet_id) {
                    uint32_t lost = received_id - expected_packet_id;
                    packet_loss_per_sec.fetch_add(lost);
                    total_packet_loss.fetch_add(lost);
                }
                expected_packet_id = received_id + 1;

                #if ECHO_EVERY > 0
                if ((received_id % ECHO_EVERY) == 0 && echoQueue) {
                    xQueueSend(echoQueue, &received_id, 0);
                }
                #endif
            }

            os_mbuf_free_chain(rx);
            struct os_mbuf* next_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
            if (next_rx) {
                int rc = ble_l2cap_recv_ready(event->receive.chan, next_rx);
                if (rc != 0) os_mbuf_free_chain(next_rx);
            }
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_TX_UNSTALLED: {
            //unstallSeq.fetch_add(1, std::memory_order_release);
            //xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DISCONNECTED: {
            g_chan.store(nullptr);
            //xSemaphoreGive(txUnstalledSem);
            Serial.println(">>> CoC channel down");
            return 0;
        }

        default:
            return 0;
    }
}

// ------------------------- GAP (connection-level) callbacks ------------------
class MyclientCallbacks : public NimBLEClientCallbacks {
    void onConnect(NimBLEClient* client) override {
        Serial.println(">>> Client is connected to Server");
        uint16_t conn_id = client->getConnHandle();
        int rc = -1;
        switch (PHY_LEVEL) {
            case 1:
                rc = ble_gap_set_prefered_le_phy(conn_id, BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_1M_MASK, 0);
                Serial.println(">>> Requesting 1M PHY...");
                break;
            case 2:
                rc = ble_gap_set_prefered_le_phy(conn_id, BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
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
        if (rc != 0) Serial.printf(">>> Failed to send PHY request. Error: %d\n", rc);
    }

    void onDisconnect(NimBLEClient* client, int reason) override {
        Serial.printf(">>> Disconnected (reason: %d). Rescanning...\n", reason);
        g_chan.store(nullptr);
        NimBLEDevice::getScan()->start(0, false);
    }

    void onPhyUpdate(NimBLEClient* client, uint8_t txPhy, uint8_t rxPhy) override {
        Serial.printf(">>> [CENTRAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }

    void onPassKeyEntry(NimBLEConnInfo& connInfo) override {
        NimBLEDevice::injectPassKey(connInfo, 123456);
    }

    void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
        if (connInfo.isEncrypted()) Serial.println("Encryption succeeded! The connection is secure.");
        else                        Serial.println("Encryption failed!");
    }
};

class MyScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        if (advertisedDevice->isAdvertisingService(NimBLEUUID(SERVICE_UUID))) {
            Serial.print("Server found with MAC: ");
            Serial.println(advertisedDevice->getAddress().toString().c_str());
            NimBLEDevice::getScan()->stop();
            advDevice = advertisedDevice;
            doConnect.store(true);
        }
    }
} scanCallbacks;

static bool connectToServer() {
    if (pClient == nullptr) {
        pClient = NimBLEDevice::createClient();
        pClient->setClientCallbacks(new MyclientCallbacks(), false);
        pClient->setConnectionParams(CONN_INTERVAL, CONN_INTERVAL, 0, 500, 160, 158);
    }

    if (!pClient->connect(advDevice)) {
        Serial.println("Connection failed.");
        return false;
    }

    if (!pClient->secureConnection()) {
        Serial.println("Security failed. Disconnecting...");
        pClient->disconnect();
        return false;
    }

    struct os_mbuf* sdu_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
    if (!sdu_rx) {
        Serial.println("Failed to allocate RX mbuf.");
        pClient->disconnect();
        return false;
    }

    int rc = ble_l2cap_connect(pClient->getConnHandle(), L2CAP_PSM, COC_MTU, sdu_rx, l2capClientEventCb, nullptr);
    if (rc != 0) {
        Serial.printf("ble_l2cap_connect failed rc=%d\n", rc);
        os_mbuf_free_chain(sdu_rx);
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

//   struct os_mbuf *m1 = os_msys_get(1, 0);
//   if (m1) {
//       uint16_t dlen1 = m1->om_omp->omp_databuf_len;
//       Serial.printf("Runtime     MSYS_1 actual: %u blocks x %u B (block_size=%lu B)\n",
//                     m1->om_omp->omp_pool->mp_num_blocks,
//                     dlen1,
//                     (unsigned long)m1->om_omp->omp_pool->mp_block_size);
//       struct os_mbuf *m2 = os_msys_get(dlen1 + 1, 0);
//       if (m2) {
//           Serial.printf("Runtime     MSYS_2 actual: %u blocks x %u B (block_size=%lu B)\n",
//                         m2->om_omp->omp_pool->mp_num_blocks,
//                         m2->om_omp->omp_databuf_len,
//                         (unsigned long)m2->om_omp->omp_pool->mp_block_size);
//           os_mbuf_free_chain(m2);
//       }
//       os_mbuf_free_chain(m1);
//   }
// }

// static void measureActualMsysPools() {
//     struct os_mbuf* held[200];
//     int n = 0;
//     int cnt1 = 0, cnt2 = 0, cntOther = 0;

//     while (n < 200) {
//         struct os_mbuf* m = os_msys_get(1, 0);
//         if (!m) break;
//         held[n++] = m;
//         uint16_t dlen = m->om_omp->omp_databuf_len;
//         if (dlen == 112) cnt1++;
//         else if (dlen == 304) cnt2++;
//         else cntOther++;
//     }

//     for (int i = 0; i < n; i++) {
//         os_mbuf_free_chain(held[i]);
//     }

//     uint32_t bytes1 = (uint32_t)cnt1 * 128;
//     uint32_t bytes2 = (uint32_t)cnt2 * 320;
//     Serial.printf("Exact MSYS_1: %d blocks x 128 B = %lu B (%.2f KiB)\n",
//                   cnt1, (unsigned long)bytes1, bytes1 / 1024.0f);
//     Serial.printf("Exact MSYS_2: %d blocks x 320 B = %lu B (%.2f KiB)\n",
//                   cnt2, (unsigned long)bytes2, bytes2 / 1024.0f);
//     Serial.printf("Exact TOTAL : %d blocks = %lu B (%.2f KiB) | Other: %d | Free after: %d\n",
//                   cnt1 + cnt2, (unsigned long)(bytes1 + bytes2),
//                   (bytes1 + bytes2) / 1024.0f, cntOther, os_msys_num_free());
// }

// static void measureActualMsys2() {
//     struct os_mbuf* held[200];
//     int n = 0;
//     int cnt2 = 0, cntOther = 0;
//     int freeBefore = os_msys_num_free();

//     while (n < 200) {
//         struct os_mbuf* m = os_msys_get(113, 0); // > 112 B -> στοχεύει απευθείας τη MSYS_2
//         if (!m) break;
//         held[n++] = m;
//         if (m->om_omp->omp_databuf_len == 304) cnt2++;
//         else cntOther++;
//     }

//     int freeWhileHeld = os_msys_num_free();

//     for (int i = 0; i < n; i++) {
//         os_mbuf_free_chain(held[i]);
//     }

//     uint32_t bytes2 = (uint32_t)cnt2 * 320;
//     Serial.printf("Exact MSYS_2: %d blocks x 320 B = %lu B (%.2f KiB) | Other: %d\n",
//                   cnt2, (unsigned long)bytes2, bytes2 / 1024.0f, cntOther);
//     Serial.printf("os_msys_num_free(): before=%d | while MSYS_2 empty=%d | after=%d\n",
//                   freeBefore, freeWhileHeld, os_msys_num_free());
// }

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("Starting NimBLE Native L2CAP Client...");
    
    Serial.printf("Config -> MSYS_1: %d x %d | ACL: %d | COC: %d\n",
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT,
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE,
                  CONFIG_BT_NIMBLE_ACL_BUF_COUNT,
                  CONFIG_BT_NIMBLE_L2CAP_COC_MAX_NUM);

    echoQueue = xQueueCreate(64, sizeof(uint32_t));
    //txUnstalledSem = xSemaphoreCreateBinary();
    initCocMemoryPool();

    NimBLEDevice::init("ESP32C6_CENTRAL");

    // measureActualMsysPools();
    // measureActualMsys2();
    //printNimbleRuntimeDiagnostics();

    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    // // Αποκλεισμός καναλιών BLE 0–8 (επικάλυψη με Wi-Fi Channel 1)
    // uint8_t chan_map[5] = { 0x00, 0xFE, 0xFF, 0xFF, 0x1F };
    // int rce = ble_hs_hci_set_chan_class(chan_map);

    // if (rce == 0) {
    //     Serial.println("Channel Map updated: Wi-Fi Ch 1 excluded!");
    // } else {
    //     Serial.printf("Failed to set Channel Map, error: %d\n", rce);
    // }
    
    NimBLEDevice::setSecurityAuth(false, true, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_ONLY);

    NimBLEScan* pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(&scanCallbacks, false);
    pScan->setActiveScan(true);
    pScan->start(0, false);
}

void loop() {
    if (doConnect.exchange(false)) {
        if (!connectToServer()) {
            NimBLEDevice::getScan()->start(0, false);
        }
    }

    if (!g_chan.load()) {
        vTaskDelay(pdMS_TO_TICKS(5));
        return;
    }

    if (resetTimers.exchange(false)) {
        last_time = millis();
        connection_start_time = last_time;
    }

    // 1. Send queued 4-byte echoes
    uint32_t id = 0;
    struct ble_l2cap_chan* c = g_chan.load();
    while (c && xQueueReceive(echoQueue, &id, 0) == pdTRUE) {
        struct os_mbuf* tx_mbuf = ble_hs_mbuf_from_flat(&id, sizeof(id));
        if (!tx_mbuf) break;
        int rc = ble_l2cap_send(c, tx_mbuf);
        if (rc == BLE_HS_EBUSY || rc == BLE_HS_ENOTCONN || rc == BLE_HS_EBADDATA) {
            os_mbuf_free_chain(tx_mbuf);
            break;
        }
    }

    // 2. Report measurements every 1000 ms (matching Notify Central format)
    unsigned long current_time = millis();
    if (current_time - last_time >= 1000) {
        uint32_t bytes        = buffer_data_length.exchange(0);
        uint32_t packets      = rx_packets.exchange(0);
        uint32_t loss_sec     = packet_loss_per_sec.exchange(0);
        uint32_t loss_tot     = total_packet_loss.load();
        int      current_rssi = (pClient != nullptr && pClient->isConnected()) ? pClient->getRssi() : 0;

        float throughput_kps = (bytes * 8.0f) / 1000.0f;
        last_time += 1000;
        unsigned long experiment_time = current_time - connection_start_time;

        Serial.printf("Total time: %lu | Packets: %lu | Throughput: %.2f kps | RSSI: %d dBm | App Loss/s: %lu | Total App Loss: %lu\n",
                      experiment_time,
                      (unsigned long)packets,
                      throughput_kps,
                      current_rssi,
                      (unsigned long)loss_sec,
                      (unsigned long)loss_tot);
    }

    vTaskDelay(pdMS_TO_TICKS(1));
}