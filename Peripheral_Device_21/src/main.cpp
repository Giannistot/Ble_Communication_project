// =============================================================================
// PERIPHERAL (device 21) - L2CAP CoC server and data SOURCE
// =============================================================================
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <cmath>
#include <cstring>
#include <vector>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_bt.h"

// ----------------------------- Configuration ---------------------------------
#define SERVICE_UUID        "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
#define L2CAP_PSM           192   // 0x00C0
#define COC_MTU             1024  // largest SDU (message) this channel accepts
#define DATA_SIZE           238   // 4 bytes id + N bytes payload
#define PHY_LEVEL           1     // 1: 1M, 2: 2M, 3: Coded S=2, 4: Coded S=8

// Real-Time QoS Deadlines (RTT thresholds in microseconds)
#define DEADLINE_STRICT_US  50000U   // 50 ms  - Real-Time Sports / IMU Control
#define DEADLINE_WBAN_US    125000U  // 125 ms - IEEE 802.15.6 Medical WBAN

// ------------------------ Private receive buffer pool ------------------------
#define COC_BUF_COUNT       16
#define COC_MBUF_BLOCK_SZ   (COC_MTU + 64)

static os_membuf_t         coc_sdu_mem[OS_MEMPOOL_SIZE(COC_BUF_COUNT, COC_MBUF_BLOCK_SZ)];
static struct os_mempool   coc_sdu_mempool;
static struct os_mbuf_pool coc_sdu_mbuf_pool;

// ------------------------------ Measurement state ----------------------------
int64_t timestamps_log[4096] = {0};
uint32_t packet_id = 0;
static std::vector<uint8_t> frame(DATA_SIZE);

// Per-second RTT statistics (integer-only inside critical section)
struct RttStats {
    uint32_t count;
    uint64_t sum_us;
    uint64_t sum_sq_us;
    uint32_t min_us;
    uint32_t max_us;
    uint32_t exp_50;
    uint32_t exp_125;
};

static portMUX_TYPE statsMux = portMUX_INITIALIZER_UNLOCKED;
static RttStats secStats = {0, 0, 0, UINT32_MAX, 0, 0, 0};

static std::atomic<bool>     reset_stats_timer{false};
static std::atomic<uint32_t> lastEchoId{0};

// Variables accessed exclusively by loop()
unsigned long stream_start_time = 0;
unsigned long last_print_time   = 0;
uint32_t total_expired_50       = 0;
uint32_t total_expired_125      = 0;

// ------------------------------ Channel state --------------------------------
static std::atomic<struct ble_l2cap_chan*> g_chan{nullptr};
static std::atomic<uint32_t>               unstallSeq{0};
static SemaphoreHandle_t                   txUnstalledSem = nullptr;

static NimBLEServer* pServer = nullptr;

static inline void resetSecStatsUnsafe() {
    secStats.count     = 0;
    secStats.sum_us    = 0;
    secStats.sum_sq_us = 0;
    secStats.min_us    = UINT32_MAX;
    secStats.max_us    = 0;
    secStats.exp_50    = 0;
    secStats.exp_125   = 0;
}

static void initCocMemoryPool() {
    int rc = os_mempool_init(&coc_sdu_mempool, COC_BUF_COUNT, COC_MBUF_BLOCK_SZ, coc_sdu_mem, "coc_sdu_pool");
    if (rc != 0) Serial.printf(">>> os_mempool_init error: %d\n", rc);
    rc = os_mbuf_pool_init(&coc_sdu_mbuf_pool, &coc_sdu_mempool, COC_MBUF_BLOCK_SZ, COC_BUF_COUNT);
    if (rc != 0) Serial.printf(">>> os_mbuf_pool_init error: %d\n", rc);
}

// ------------------------- L2CAP event handler (host task) -------------------
static int l2capServerEventCb(struct ble_l2cap_event* event, void* arg) {
    switch (event->type) {
        case BLE_L2CAP_EVENT_COC_ACCEPT: {
            struct os_mbuf* sdu_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
            if (!sdu_rx) return BLE_HS_ENOMEM;
            return ble_l2cap_recv_ready(event->accept.chan, sdu_rx);
        }

        case BLE_L2CAP_EVENT_COC_CONNECTED: {
            if (event->connect.status != 0) {
                Serial.printf(">>> CoC connect failed, status: %d\n", event->connect.status);
                return 0;
            }
            struct ble_l2cap_chan_info info;
            ble_l2cap_get_chan_info(event->connect.chan, &info);
            Serial.printf(">>> CoC channel up! Our MTU: %u | Peer MTU: %u\n",
                          info.our_l2cap_mtu, info.peer_l2cap_mtu);

            packet_id = 0;
            lastEchoId.store(0);
            memset(timestamps_log, 0, sizeof(timestamps_log));

            portENTER_CRITICAL(&statsMux);
            resetSecStatsUnsafe();
            portEXIT_CRITICAL(&statsMux);

            reset_stats_timer.store(true);
            g_chan.store(event->connect.chan);
            xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DATA_RECEIVED: {
            int64_t end_time = esp_timer_get_time();
            struct os_mbuf* rx = event->receive.sdu_rx;
            uint16_t len = OS_MBUF_PKTLEN(rx);

            if (len == sizeof(uint32_t)) {
                uint32_t received_id = 0;
                os_mbuf_copydata(rx, 0, sizeof(uint32_t), &received_id);
                lastEchoId.store(received_id);

                int64_t start_time = timestamps_log[received_id % 4096];
                if (start_time > 0 && end_time >= start_time) {
                    uint32_t rtt_us = (uint32_t)(end_time - start_time);

                    portENTER_CRITICAL(&statsMux);
                    secStats.count++;
                    secStats.sum_us    += rtt_us;
                    secStats.sum_sq_us += (uint64_t)rtt_us * (uint64_t)rtt_us;
                    if (rtt_us < secStats.min_us) secStats.min_us = rtt_us;
                    if (rtt_us > secStats.max_us) secStats.max_us = rtt_us;
                    if (rtt_us > DEADLINE_STRICT_US) secStats.exp_50++;
                    if (rtt_us > DEADLINE_WBAN_US)   secStats.exp_125++;
                    portEXIT_CRITICAL(&statsMux);
                }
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
            unstallSeq.fetch_add(1, std::memory_order_release);
            xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        case BLE_L2CAP_EVENT_COC_DISCONNECTED: {
            g_chan.store(nullptr);
            unstallSeq.fetch_add(1, std::memory_order_release);
            xSemaphoreGive(txUnstalledSem);
            Serial.println(">>> CoC channel down");
            return 0;
        }

        default:
            return 0;
    }
}

// ------------------------- GAP (connection-level) callbacks ------------------
class serverCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        Serial.println(">>> Device connected.");
        int rc = -1;
        switch (PHY_LEVEL) {
            case 1:
                rc = ble_gap_set_prefered_le_phy(connInfo.getConnHandle(), BLE_GAP_LE_PHY_1M_MASK, BLE_GAP_LE_PHY_1M_MASK, 0);
                Serial.println(">>> Peripheral explicitly requested 1M PHY.");
                break;
            case 2:
                rc = ble_gap_set_prefered_le_phy(connInfo.getConnHandle(), BLE_GAP_LE_PHY_2M_MASK, BLE_GAP_LE_PHY_2M_MASK, 0);
                Serial.println(">>> Peripheral explicitly requested 2M PHY.");
                break;
            case 3:
                rc = ble_gap_set_prefered_le_phy(connInfo.getConnHandle(), BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_S2);
                Serial.println(">>> Peripheral explicitly requested Coded PHY (S=2).");
                break;
            case 4:
                rc = ble_gap_set_prefered_le_phy(connInfo.getConnHandle(), BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_MASK, BLE_GAP_LE_PHY_CODED_S8);
                Serial.println(">>> Peripheral explicitly requested Coded PHY (S=8).");
                break;
        }
        if (rc != 0) Serial.printf(">>> Failed to send PHY request. Error: %d\n", rc);

    }

    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
        g_chan.store(nullptr);
        xSemaphoreGive(txUnstalledSem);
        Serial.printf(">>> Device %d disconnected. Reason code: %d.\n", connInfo.getConnHandle(), reason);
        NimBLEDevice::startAdvertising();
    }

    void onPhyUpdate(NimBLEConnInfo& connInfo, uint8_t txPhy, uint8_t rxPhy) override {
        Serial.printf(">>> [PERIPHERAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }
};

// Dynamically caps the timeout passed to pdMS_TO_TICKS() to the time remaining
// until the next 1-second report mark. Keeps the normal max_ms limit (50/5/2 ms)
// during most of the second and trims it only in the final milliseconds so the
// wait aligns closely with the 1 Hz print instead of overshooting it. Acts as an
// upper bound only (e.g., TX_UNSTALLED can still wake the task earlier).
static inline uint32_t cappedTimeoutMs(unsigned long last_print, uint32_t max_ms) {
    unsigned long elapsed = millis() - last_print;
    if (elapsed >= 1000) return 0;
    unsigned long rem = 1000 - elapsed;
    return (rem < max_ms) ? (uint32_t)rem : max_ms;
}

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

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("Starting NimBLE Native L2CAP Server...");
    Serial.printf("Config -> MSYS_1: %d x %d | ACL: %d | COC: %d\n",
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT,
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE,
                  CONFIG_BT_NIMBLE_ACL_BUF_COUNT,
                  CONFIG_BT_NIMBLE_L2CAP_COC_MAX_NUM);

    txUnstalledSem = xSemaphoreCreateBinary();
    initCocMemoryPool();

    for (int i = 4; i < DATA_SIZE; i++) {
        if (i % 3 == 0)      frame[i] = 175;
        else if (i % 3 == 1) frame[i] = 217;
        else                 frame[i] = 33;
    }

    NimBLEDevice::init("First_NimBle_21");

    //measureActualMsysPools();
    
    NimBLEDevice::setPower(ESP_PWR_LVL_P18);

    NimBLEDevice::setSecurityAuth(false, true, true);
    NimBLEDevice::setSecurityPasskey(123456);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new serverCallbacks());
    pServer->start();

    int rc = ble_l2cap_create_server(L2CAP_PSM, COC_MTU, l2capServerEventCb, nullptr);
    Serial.printf("L2CAP server PSM %d register rc=%d\n", L2CAP_PSM, rc);

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->enableScanResponse(true);
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->setMinInterval(144);
    pAdvertising->setMaxInterval(144);
    pAdvertising->start();
}

void loop() {
    struct ble_l2cap_chan* c = g_chan.load();
    if (c == nullptr) {
        vTaskDelay(pdMS_TO_TICKS(5));
        return;
    }

    unsigned long now = millis();

    // Αρχικοποίηση χρονόμετρου & αθροιστών μόλις ανοίξει το κανάλι L2CAP
    if (reset_stats_timer.exchange(false)) {
        stream_start_time = now;
        last_print_time   = now;
        total_expired_50  = 0;
        total_expired_125 = 0;
    }

    // 1-second RTT & Deadline-Expired summary (συγχρονισμένο 1 Hz με τον Central)
    if (now - last_print_time >= 1000) {
        RttStats snap;
        portENTER_CRITICAL(&statsMux);
        snap = secStats;
        resetSecStatsUnsafe();
        portEXIT_CRITICAL(&statsMux);

        total_expired_50  += snap.exp_50;
        total_expired_125 += snap.exp_125;

        double avg_rtt_ms = 0.0;
        double std_rtt_ms = 0.0;
        double min_rtt_ms = 0.0;
        double max_rtt_ms = 0.0;
        double exp50_pct  = 0.0;

        if (snap.count > 0) {
            double n      = (double)snap.count;
            double avg_us = (double)snap.sum_us / n;
            avg_rtt_ms    = avg_us / 1000.0;
            min_rtt_ms    = (double)snap.min_us / 1000.0;
            max_rtt_ms    = (double)snap.max_us / 1000.0;
            exp50_pct     = ((double)snap.exp_50 * 100.0) / n;

            if (snap.count > 1) {
                double sum_sq_diff = (double)snap.sum_sq_us - ((double)snap.sum_us * (double)snap.sum_us) / n;
                if (sum_sq_diff < 0.0) sum_sq_diff = 0.0;
                std_rtt_ms = sqrt(sum_sq_diff / (n - 1.0)) / 1000.0;
            }
        }

        unsigned long experiment_time = now - stream_start_time;

        Serial.printf("Total time: %lu | Echoes: %lu | Avg: %.2f ms | Std: %.2f ms | Min: %.2f ms | Max: %.2f ms | Exp>50ms: %lu (%.1f%%) | Exp>125ms: %lu | TotExp50: %lu | TotExp125: %lu\n",
                      experiment_time,
                      (unsigned long)snap.count,
                      avg_rtt_ms,
                      std_rtt_ms,
                      min_rtt_ms,
                      max_rtt_ms,
                      (unsigned long)snap.exp_50,
                      exp50_pct,
                      (unsigned long)snap.exp_125,
                      (unsigned long)total_expired_50,
                      (unsigned long)total_expired_125);

        last_print_time += 1000;
    }

    // Build & send next frame
    uint32_t next_packet_id = packet_id + 1;
    memcpy(frame.data(), &next_packet_id, sizeof(next_packet_id));

    struct os_mbuf* tx_mbuf = ble_hs_mbuf_from_flat(frame.data(), DATA_SIZE);
    if (!tx_mbuf) {
        uint32_t wait_ms = cappedTimeoutMs(last_print_time, 2);
        if (wait_ms > 0) vTaskDelay(pdMS_TO_TICKS(wait_ms));
        return;
    }

    timestamps_log[next_packet_id % 4096] = esp_timer_get_time();

    uint32_t seqBefore = unstallSeq.load(std::memory_order_acquire);
    int rc = ble_l2cap_send(c, tx_mbuf);

    if (rc == 0) {
        packet_id = next_packet_id;
        taskYIELD();
    } else if (rc == BLE_HS_ESTALLED) {
        packet_id = next_packet_id;
        if (unstallSeq.load(std::memory_order_acquire) == seqBefore) {
            uint32_t wait_ms = cappedTimeoutMs(last_print_time, 50);
            if (wait_ms > 0) xSemaphoreTake(txUnstalledSem, pdMS_TO_TICKS(wait_ms));
        }
    } else if (rc == BLE_HS_EBUSY) {
        os_mbuf_free_chain(tx_mbuf);
        if (unstallSeq.load(std::memory_order_acquire) == seqBefore) {
            uint32_t wait_ms = cappedTimeoutMs(last_print_time, 50);
            if (wait_ms > 0) xSemaphoreTake(txUnstalledSem, pdMS_TO_TICKS(wait_ms));
        }
    } else if (rc == BLE_HS_ENOTCONN || rc == BLE_HS_EBADDATA) {
        os_mbuf_free_chain(tx_mbuf);
        uint32_t wait_ms = cappedTimeoutMs(last_print_time, 5);
        if (wait_ms > 0) vTaskDelay(pdMS_TO_TICKS(wait_ms));
    } else {
        os_mbuf_free_chain(tx_mbuf);
        uint32_t wait_ms = cappedTimeoutMs(last_print_time, 2);
        if (wait_ms > 0) vTaskDelay(pdMS_TO_TICKS(wait_ms));
    }
}