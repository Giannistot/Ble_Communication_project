// =============================================================================
// PERIPHERAL (device 21) - L2CAP CoC server and data SOURCE
//
// What this sketch does:
//   * Advertises, then accepts the L2CAP connection-oriented channel (CoC) that
//     the central opens on PSM 192.
//   * Sends 238-byte frames (4-byte packet id + 234-byte payload) as fast as the
//     channel allows.
//   * Receives a tiny 4-byte echo (the packet id) from the central every
//     ECHO_EVERY packets and turns it into a latency sample (RTT / 2).
//
// Flow control:
//   L2CAP LE credit-based flow control is implemented by the NimBLE host.
//   The sender may transmit only while it holds credits. The receiver hands
//   credits back when it provides a fresh receive buffer (ble_l2cap_recv_ready).
//   This code only has to (a) supply receive buffers and (b) respect the
//   "stalled" signals returned by ble_l2cap_send().
// =============================================================================
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <cstring>
#include <vector>
#include "esp_timer.h"   // esp_timer_get_time(): microsecond clock used for latency
// The host headers below are already pulled in by NimBLEDevice.h:
// #include "host/ble_gap.h"
// #include "host/ble_hs.h"
// #include "host/ble_l2cap.h"
// #include "os/os_mbuf.h"
// #include "os/os_mempool.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"    // queue: host task -> loop() hand-off of latency samples
#include "freertos/semphr.h"   // binary semaphore: loop() sleeps until credits return

// ----------------------------- Configuration ---------------------------------
// Only used so the central can find this device while scanning (no GATT here).
#define SERVICE_UUID        "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
// Must be identical on both devices.
#define L2CAP_PSM           192   // 0x00C0 (dynamic LE PSM range 0x0080-0x00FF)
#define COC_MTU             1024  // largest SDU (message) this channel accepts
#define DATA_SIZE           450// 4 bytes id + N bytes payload (same as the GATT tests)
#define PHY_LEVEL           4     // 1: 1M, 2: 2M, 3: Coded S=2, 4: Coded S=8


// ------------------------ Private receive buffer pool ------------------------
// Why a private pool? Sending takes mbufs from the NimBLE shared pool (MSYS_1).
// If receiving also used it, a fast sender could drain the shared pool. Then no
// receive buffer could be provided, no credits would be returned and the
// channel would freeze. A dedicated pool keeps receive capacity guaranteed.
#define COC_BUF_COUNT       16                  // number of receive buffers in the pool
// Block size = MTU + room for the mbuf headers (about 24 bytes), so one whole
// SDU fits in a single block (no mbuf chaining).
#define COC_MBUF_BLOCK_SZ   (COC_MTU + 64)

// Three layers: raw RAM -> fixed-size block manager -> mbuf pool built on top.
static os_membuf_t         coc_sdu_mem[OS_MEMPOOL_SIZE(COC_BUF_COUNT, COC_MBUF_BLOCK_SZ)]; // raw memory
static struct os_mempool   coc_sdu_mempool;     // tracks which blocks are free
static struct os_mbuf_pool coc_sdu_mbuf_pool;   // tells NimBLE to use the blocks as mbufs

// ------------------------------ Measurement state ----------------------------
int64_t timestamps_log[4096] = {0};   // send time (us) of packet id, ring buffer indexed by id % 4096
uint32_t packet_id = 0;               // id of the last frame accepted by the stack
static std::vector<uint8_t> frame(DATA_SIZE);   // reusable frame buffer (id + payload)

struct LatSample { uint32_t id; int64_t rtt_us; };   // one latency measurement
static QueueHandle_t latQueue = nullptr;             // host task -> loop(): printing happens outside the host task

//-----------------------Baseline check----------------------------------------------
static std::atomic<uint32_t> lastEchoId{0};   // highest id echoed back by the central

// ------------------------------ Channel state --------------------------------
// Written by the NimBLE host task (callbacks), read by loop(): they run in
// different tasks, hence std::atomic.
static std::atomic<struct ble_l2cap_chan*> g_chan{nullptr};   // the open channel (nullptr = none)
// static std::atomic<bool>                   chanUp{false};     // channel is connected
static std::atomic<uint32_t>               unstallSeq{0};     // counts "TX unstalled" events (avoids a lost wake-up)
static SemaphoreHandle_t                   txUnstalledSem = nullptr;   // loop() sleeps on it while out of credits

static NimBLEServer* pServer = nullptr;

// Initialise the private receive pool. Called once from setup().
static void initCocMemoryPool() {
    // Layer 1: split coc_sdu_mem into COC_BUF_COUNT blocks of COC_MBUF_BLOCK_SZ bytes.
    int rc = os_mempool_init(&coc_sdu_mempool, COC_BUF_COUNT, COC_MBUF_BLOCK_SZ, coc_sdu_mem, "coc_sdu_pool");
    if (rc != 0) Serial.printf(">>> os_mempool_init error: %d\n", rc);
    // Layer 2: expose those blocks to NimBLE as an mbuf pool.
    rc = os_mbuf_pool_init(&coc_sdu_mbuf_pool, &coc_sdu_mempool, COC_MBUF_BLOCK_SZ, COC_BUF_COUNT);
    if (rc != 0) Serial.printf(">>> os_mbuf_pool_init error: %d\n", rc);
}

// ------------------------- L2CAP event handler (host task) -------------------
// NimBLE calls this for every channel event, from its own host task. Keep the
// work short here and never block: heavy work (printing, sending) belongs in loop().
static int l2capServerEventCb(struct ble_l2cap_event* event, void* arg) {
    switch (event->type) {
        // The central asks to open a channel on our PSM. Supply a receive buffer
        // to accept; returning a non-zero value rejects the connection.
        case BLE_L2CAP_EVENT_COC_ACCEPT: {
            struct os_mbuf* sdu_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);   // take one block from our pool
            if (!sdu_rx) return BLE_HS_ENOMEM;
            return ble_l2cap_recv_ready(event->accept.chan, sdu_rx);   // hand it to NimBLE: "write the next incoming SDU here"
        }

        // Channel is open: reset the measurement state and wake loop().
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
            if (latQueue) xQueueReset(latQueue);

            g_chan.store(event->connect.chan);
            //chanUp.store(true);
            xSemaphoreGive(txUnstalledSem);   // let loop() start sending
            return 0;
        }

        // A complete SDU arrived. On this device that is the 4-byte echo of a
        // packet id sent by the central.
        case BLE_L2CAP_EVENT_COC_DATA_RECEIVED: {
            int64_t end_time = esp_timer_get_time();           // arrival time, taken first for accuracy
            struct os_mbuf* rx = event->receive.sdu_rx;        // the buffer we gave NimBLE; it is ours again now
            uint16_t len = OS_MBUF_PKTLEN(rx);

            if (len == sizeof(uint32_t)) {
                uint32_t received_id = 0;
                os_mbuf_copydata(rx, 0, sizeof(uint32_t), &received_id);
                lastEchoId.store(received_id);
                int64_t start_time = timestamps_log[received_id % 4096];   // when that packet was sent
                if (start_time > 0 && end_time >= start_time && latQueue) {
                    LatSample s{received_id, end_time - start_time};   // RTT in microseconds
                    xQueueSend(latQueue, &s, 0);   // non-blocking: if the queue is full we just lose one sample
                }
            }

            // Return the used buffer to the pool FIRST, then immediately provide a
            // fresh one so the stack can send credits back to the peer.
            os_mbuf_free_chain(rx);
            struct os_mbuf* next_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
            if (next_rx) {
                int rc = ble_l2cap_recv_ready(event->receive.chan, next_rx);
                if (rc != 0) os_mbuf_free_chain(next_rx);   // not accepted: give the block back, avoid a leak
            }
            return 0;
        }

        // Credits arrived after we ran out: sending may continue. Wake loop().
        case BLE_L2CAP_EVENT_COC_TX_UNSTALLED: {
            unstallSeq.fetch_add(1, std::memory_order_release);
            xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        // Channel closed: clear the state and wake loop() so it does not wait forever.
        case BLE_L2CAP_EVENT_COC_DISCONNECTED: {
            //chanUp.store(false);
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
    // A central connected (this is the ACL link; the L2CAP channel comes later).
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        Serial.println(">>> Device connected.");
        int rc = -1;
        // Ask the controller for the PHY selected by PHY_LEVEL.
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

    // Link lost: reset the channel state, wake loop() and advertise again.
    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
        //chanUp.store(false);
        g_chan.store(nullptr);
        xSemaphoreGive(txUnstalledSem);
        Serial.printf(">>> Device %d disconnected. Reason code: %d.\n", connInfo.getConnHandle(), reason);
        NimBLEDevice::startAdvertising();
    }

    // Reports the PHY that was actually negotiated (check that it matches PHY_LEVEL).
    void onPhyUpdate(NimBLEConnInfo& connInfo, uint8_t txPhy, uint8_t rxPhy) {
        Serial.printf(">>> [PERIPHERAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }
};

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("Starting NimBLE Native L2CAP Server...");
    // Print the buffer configuration actually compiled in, to confirm the override header was applied.
    Serial.printf("Config -> MSYS_1: %d x %d | ACL: %d | COC: %d\n",
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT,
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE,
                  CONFIG_BT_NIMBLE_ACL_BUF_COUNT,
                  CONFIG_BT_NIMBLE_L2CAP_COC_MAX_NUM);

    latQueue = xQueueCreate(128, sizeof(LatSample));
    txUnstalledSem = xSemaphoreCreateBinary();
    initCocMemoryPool();

    // Fill the payload once (bytes 0-3 are reserved for the packet id, written per frame).
    for (int i = 4; i < DATA_SIZE; i++) {
        if (i % 3 == 0)      frame[i] = 175;
        else if (i % 3 == 1) frame[i] = 217;
        else                 frame[i] = 33;
    }

    NimBLEDevice::init("First_NimBle_21");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);   // maximum TX power (+9 dBm)
    NimBLEDevice::setSecurityAuth(false, true, true);
    NimBLEDevice::setSecurityPasskey(123456);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new serverCallbacks());
    pServer->start();

    // Register the L2CAP PSM directly with the NimBLE host (no C++ wrapper).
    // From now on the central may open a channel on this PSM.
    int rc = ble_l2cap_create_server(L2CAP_PSM, COC_MTU, l2capServerEventCb, nullptr);
    Serial.printf("L2CAP server PSM %d register rc=%d\n", L2CAP_PSM, rc);

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->enableScanResponse(true);
    pAdvertising->addServiceUUID(SERVICE_UUID);   // lets the central recognise this device
    pAdvertising->setMinInterval(144);            // 144 * 0.625 ms = 90 ms
    pAdvertising->setMaxInterval(144);
    pAdvertising->start();
}

// loop() is the data source: it builds one frame per iteration and sends it,
// waiting whenever the channel runs out of credits.
void loop() {
    // 1. Print queued latency samples (done here, outside the host task, because Serial is slow).
    LatSample s;
    while (xQueueReceive(latQueue, &s, 0) == pdTRUE) {
        Serial.printf("ID: %lu | Latency: %.2f ms\n",
                      (unsigned long)s.id, s.rtt_us / 1000.0f);   //  latency = RTT , in ms
        
    }

    // Nothing to send until the channel is up.
    struct ble_l2cap_chan* c = g_chan.load();
    if (c == nullptr) {//!chanUp.load() || c == nullptr
        vTaskDelay(pdMS_TO_TICKS(5));
        return;
    }
    //*********************************************************
    // BASELINE: one packet in flight. Wait for the echo of the previous packet,
    // but give up after 1 s so a lost echo cannot freeze the test.
    // if (packet_id > 0 && lastEchoId.load() < packet_id) {
    //     int64_t waited = esp_timer_get_time() - timestamps_log[packet_id % 4096];
    //     if (waited < 1000000) {          // less than 1 s: keep waiting
    //         vTaskDelay(pdMS_TO_TICKS(1));
    //         return;
    //     }
    // }
    //*********************************************************
    // 2. Build the next frame: packet id in the first 4 bytes, then the fixed payload.
    uint32_t next_packet_id = packet_id + 1;
    memcpy(frame.data(), &next_packet_id, sizeof(next_packet_id));

    // Copy the frame into an mbuf taken from the NimBLE shared pool.
    struct os_mbuf* tx_mbuf = ble_hs_mbuf_from_flat(frame.data(), DATA_SIZE);
    if (!tx_mbuf) {
        vTaskDelay(pdMS_TO_TICKS(2));   // shared pool temporarily empty: wait and retry
        return;
    }

    timestamps_log[next_packet_id % 4096] = esp_timer_get_time();   // remember when it was sent (for latency)

    // 3. Send, then wait for credits if needed (the wait is capped at 50 ms, so it can never hang).
    //    Snapshot unstallSeq first: if an "unstalled" event arrives between the send
    //    and the wait, the counter changes and we skip the wait.
    uint32_t seqBefore = unstallSeq.load(std::memory_order_acquire);
    int rc = ble_l2cap_send(c, tx_mbuf);

    if (rc == 0) {
        // Sent. Ownership of tx_mbuf passed to NimBLE, which frees it after transmission.
        packet_id = next_packet_id;
        taskYIELD();
    } else if (rc == BLE_HS_ESTALLED) {
        // Accepted by NimBLE (so it is not freed here), but no credits are left:
        // it will go out when credits return. Wait for BLE_L2CAP_EVENT_COC_TX_UNSTALLED.
        packet_id = next_packet_id;
        if (unstallSeq.load(std::memory_order_acquire) == seqBefore) {
            xSemaphoreTake(txUnstalledSem, pdMS_TO_TICKS(50));
        }
    } else if (rc == BLE_HS_EBUSY) {
        // NOT accepted: the previous SDU is still waiting for credits.
        // We still own the mbuf, so free it; the same packet id is retried next iteration.
        os_mbuf_free_chain(tx_mbuf);
        if (unstallSeq.load(std::memory_order_acquire) == seqBefore) {
            xSemaphoreTake(txUnstalledSem, pdMS_TO_TICKS(50));
        }
    } else if (rc == BLE_HS_ENOTCONN || rc == BLE_HS_EBADDATA) {
        // Not connected or invalid data: not accepted, so free the mbuf and back off.
        os_mbuf_free_chain(tx_mbuf);
        vTaskDelay(pdMS_TO_TICKS(5));
    } else {
        // Other error, e.g. BLE_HS_ENOMEM (temporary out of memory): back off and retry.
        // NOTE: tx_mbuf is not freed on this path. Check in the NimBLE source whether
        // ble_l2cap_send() consumes the mbuf on failure; if it does not, this leaks one block per hit.
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}