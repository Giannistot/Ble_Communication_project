// =============================================================================
// CENTRAL (device 20) - L2CAP CoC client and data SINK
//
// What this sketch does:
//   * Scans for the peripheral (by service UUID), connects, encrypts the link and
//     opens an L2CAP connection-oriented channel (CoC) on PSM 192.
//   * Receives the 238-byte frames (4-byte packet id + 234-byte payload) and,
//     once per second, prints throughput, packets received and packet loss.
//   * Sends a tiny 4-byte echo (the packet id) back every ECHO_EVERY packets so
//     the peripheral can measure latency.
//
// Flow control:
//   L2CAP LE credit-based flow control is implemented by the NimBLE host.
//   The central gives credits to the peripheral by supplying a fresh receive
//   buffer (ble_l2cap_recv_ready) every time a frame has been consumed. If the
//   central ever has no free receive buffer, no credits are returned and the
//   peripheral stalls.
// =============================================================================
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <cstring>
// #include <vector>
// The host headers below are already pulled in by NimBLEDevice.h:
// #include "host/ble_gap.h"
// #include "host/ble_hs.h"
// #include "host/ble_l2cap.h"
// #include "os/os_mbuf.h"
// #include "os/os_mempool.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"    // queue: host task -> loop() hand-off of echo requests
#include "freertos/semphr.h"   // semaphore (declared and given here, but never waited on in this sketch)

// ----------------------------- Configuration ---------------------------------
// Used only to recognise the peripheral while scanning (no GATT here).
#define SERVICE_UUID  "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
// Must be identical on both devices.
#define L2CAP_PSM     192
#define COC_MTU       1024
#define PHY_LEVEL     4     // 1: 1M, 2: 2M, 3: Coded S=2, 4: Coded S=8
#define CONN_INTERVAL 320    // Number * 1.25 ms =  ms
// Echo every N-th packet, so the return traffic does not clog the link and the
// latency stays clean (0 = echo disabled).
#define ECHO_EVERY    50

// ------------------------ Private receive buffer pool ------------------------
// The central receives the bulk of the traffic, so its receive buffers come from
// a dedicated pool instead of the NimBLE shared pool (MSYS_1). That way receive
// capacity (= credits we can hand out) can never be starved by other users of
// the shared pool.
#define COC_BUF_COUNT     16                  // number of receive buffers in the pool
// Block size = MTU + room for the mbuf headers (about 24 bytes), so one whole
// SDU fits in a single block (no mbuf chaining).
#define COC_MBUF_BLOCK_SZ (COC_MTU + 64)

// Three layers: raw RAM -> fixed-size block manager -> mbuf pool built on top.
static os_membuf_t         coc_sdu_mem[OS_MEMPOOL_SIZE(COC_BUF_COUNT, COC_MBUF_BLOCK_SZ)]; // raw memory
static struct os_mempool   coc_sdu_mempool;     // tracks which blocks are free
static struct os_mbuf_pool coc_sdu_mbuf_pool;   // tells NimBLE to use the blocks as mbufs

// ------------------------------ Connection state -----------------------------
static const NimBLEAdvertisedDevice* advDevice = nullptr;   // peripheral found by the scan
static NimBLEClient* pClient = nullptr;                      // created once, reused after reconnects

// Flags shared between the host-task callbacks and loop() (different tasks, hence atomics).
static std::atomic<bool>                   doConnect{false};    // scan found the peripheral: loop() should connect
// static std::atomic<bool>                   chanUp{false};       // L2CAP channel is connected
static std::atomic<bool>                   resetTimers{false};  // restart the 1-second report timer on (re)connect
static std::atomic<struct ble_l2cap_chan*> g_chan{nullptr};     // the open channel (nullptr = none)
// unstallSeq and txUnstalledSem are updated below but never used for waiting in the
// central; they are leftovers from the peripheral sketch and are harmless.
static std::atomic<uint32_t>               unstallSeq{0};
static SemaphoreHandle_t                   txUnstalledSem = nullptr;

// ------------------------------ Measurement state ----------------------------
static std::atomic<uint32_t> buffer_data_length{0};     // payload bytes received in the current second (id excluded)
static std::atomic<uint32_t> rx_packets{0};             // frames received in the current second
static std::atomic<uint32_t> total_packet_loss{0};      // frames missing since the channel opened
static std::atomic<uint32_t> packet_loss_per_sec{0};    // frames missing in the current second
static uint32_t              expected_packet_id = 1;    // next id we expect; a jump means loss (written only by the host task)

static QueueHandle_t echoQueue = nullptr;   // ids to echo back, filled by the host task, drained by loop()
unsigned long last_time = 0;                // start of the current 1-second report window
unsigned long connection_start_time = 0;    // time zero of the experiment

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
// work short here and never block: sending and printing belong in loop().
static int l2capClientEventCb(struct ble_l2cap_event* event, void* arg) {
    switch (event->type) {
        // Result of ble_l2cap_connect(): the channel is open (or failed).
        case BLE_L2CAP_EVENT_COC_CONNECTED: {
            if (event->connect.status != 0) {
                Serial.printf(">>> CoC connect failed, status: %d\n", event->connect.status);
                return 0;
            }
            struct ble_l2cap_chan_info info;
            ble_l2cap_get_chan_info(event->connect.chan, &info);
            Serial.printf(">>> CoC channel up! Our MTU: %u | Peer MTU: %u. Waiting for data...\n",
                          info.our_l2cap_mtu, info.peer_l2cap_mtu);

            // Start every experiment from zero.
            expected_packet_id = 1;
            buffer_data_length.store(0);
            rx_packets.store(0);
            packet_loss_per_sec.store(0);
            total_packet_loss.store(0);
            if (echoQueue) xQueueReset(echoQueue);

            g_chan.store(event->connect.chan);
            resetTimers.store(true);   // loop() restarts the report timer
            //chanUp.store(true);
            xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        // A complete SDU (one frame from the peripheral) has arrived.
        case BLE_L2CAP_EVENT_COC_DATA_RECEIVED: {
            struct os_mbuf* rx = event->receive.sdu_rx;   // the buffer we gave NimBLE; it is ours again now
            uint16_t length = OS_MBUF_PKTLEN(rx);

            if (length >= sizeof(uint32_t)) {
                uint32_t received_id = 0;
                os_mbuf_copydata(rx, 0, sizeof(uint32_t), &received_id);   // first 4 bytes = packet id

                // Count payload only (frame length minus the 4-byte id).
                buffer_data_length.fetch_add(length - sizeof(uint32_t));
                rx_packets.fetch_add(1);

                // Gap in the sequence = lost frames. L2CAP is reliable and ordered,
                // so this should stay at 0; it works as a verification.
                if (received_id > expected_packet_id) {
                    uint32_t lost = received_id - expected_packet_id;
                    packet_loss_per_sec.fetch_add(lost);
                    total_packet_loss.fetch_add(lost);
                }
                expected_packet_id = received_id + 1;

                // Ask loop() to echo every ECHO_EVERY-th id back (used for latency on the peripheral).
                #if ECHO_EVERY > 0
                if ((received_id % ECHO_EVERY) == 0 && echoQueue) {
                    xQueueSend(echoQueue, &received_id, 0);   // non-blocking: a full queue only loses a latency sample
                }
                #endif
            }

            // Return the used buffer to the pool FIRST, then immediately provide a
            // fresh one so the stack can send credits back to the peripheral.
            // If no buffer is provided here, the peripheral eventually stalls.
            os_mbuf_free_chain(rx);
            struct os_mbuf* next_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
            if (next_rx) {
                int rc = ble_l2cap_recv_ready(event->receive.chan, next_rx);
                if (rc != 0) os_mbuf_free_chain(next_rx);   // not accepted: give the block back, avoid a leak
            }
            return 0;
        }

        // Credits arrived after the central itself ran out (only matters for the echoes).
        case BLE_L2CAP_EVENT_COC_TX_UNSTALLED: {
            unstallSeq.fetch_add(1, std::memory_order_release);
            xSemaphoreGive(txUnstalledSem);
            return 0;
        }

        // Channel closed: clear the state.
        case BLE_L2CAP_EVENT_COC_DISCONNECTED: {
            //chanUp.store(false);
            g_chan.store(nullptr);
            xSemaphoreGive(txUnstalledSem);
            Serial.println(">>> CoC channel down");
            return 0;
        }

        default:
            return 0;
    }
}

// ------------------------- GAP (connection-level) callbacks ------------------
class MyclientCallbacks : public NimBLEClientCallbacks {
    // ACL link established (the L2CAP channel is opened later, in connectToServer()).
    void onConnect(NimBLEClient* client) override {
        Serial.println(">>> Client is connected to Server");
        uint16_t conn_id = client->getConnHandle();
        int rc = -1;
        // Ask the controller for the PHY selected by PHY_LEVEL.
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

    // Link lost: clear the channel state and start scanning again.
    void onDisconnect(NimBLEClient* client, int reason) override {
        Serial.printf(">>> Disconnected (reason: %d). Rescanning...\n", reason);
        //chanUp.store(false);
        g_chan.store(nullptr);
        NimBLEDevice::getScan()->start(0, false);
    }

    // Reports the PHY that was actually negotiated (check that it matches PHY_LEVEL).
    void onPhyUpdate(NimBLEClient* client, uint8_t txPhy, uint8_t rxPhy) {
        Serial.printf(">>> [CENTRAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }

    // The peripheral displays the passkey; here it is entered automatically (same value on both sides).
    void onPassKeyEntry(NimBLEConnInfo& connInfo) override {
        NimBLEDevice::injectPassKey(connInfo, 123456);
    }

    // Pairing finished: confirm that the link is encrypted (kept as in the earlier experiments).
    void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
        if (connInfo.isEncrypted()) Serial.println("Encryption succeeded! The connection is secure.");
        else                        Serial.println("Encryption failed!");
    }
};

// Called for every advertising device found. Picks the one that advertises our service UUID.
class MyScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        if (advertisedDevice->isAdvertisingService(NimBLEUUID(SERVICE_UUID))) {
            Serial.print("Server found with MAC: ");
            Serial.println(advertisedDevice->getAddress().toString().c_str());
            NimBLEDevice::getScan()->stop();    // stop scanning before connecting
            advDevice = advertisedDevice;       // remember the device
            doConnect.store(true);              // connecting is done from loop(), not from this callback
        }
    }
} scanCallbacks;

// Connects, secures the link and requests the L2CAP channel.
// Returning true does NOT mean the channel is up: ble_l2cap_connect() is asynchronous
// and the result arrives later as BLE_L2CAP_EVENT_COC_CONNECTED (which sets chanUp).
static bool connectToServer() {
    if (pClient == nullptr) {
        pClient = NimBLEDevice::createClient();
        pClient->setClientCallbacks(new MyclientCallbacks(), false);
        // min/max interval (1.25 ms units), latency, supervision timeout (10 ms units),
        // scan interval and window (0.625 ms units).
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

    // Open the L2CAP CoC channel directly through the NimBLE host.
    // The first receive buffer must be supplied with the connect request.
    struct os_mbuf* sdu_rx = os_mbuf_get_pkthdr(&coc_sdu_mbuf_pool, 0);
    if (!sdu_rx) {
        Serial.println("Failed to allocate RX mbuf.");
        pClient->disconnect();
        return false;
    }

    int rc = ble_l2cap_connect(pClient->getConnHandle(), L2CAP_PSM, COC_MTU, sdu_rx, l2capClientEventCb, nullptr);
    if (rc != 0) {
        Serial.printf("ble_l2cap_connect failed rc=%d\n", rc);
        os_mbuf_free_chain(sdu_rx);   // request not accepted: give the block back
        pClient->disconnect();
        return false;
    }
    return true;
}

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("Starting NimBLE Native L2CAP Client...");
    // Print the buffer configuration actually compiled in, to confirm the override header was applied.
    Serial.printf("Config -> MSYS_1: %d x %d | ACL: %d | COC: %d\n",
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT,
                  CONFIG_BT_NIMBLE_MSYS_1_BLOCK_SIZE,
                  CONFIG_BT_NIMBLE_ACL_BUF_COUNT,
                  CONFIG_BT_NIMBLE_L2CAP_COC_MAX_NUM);

    echoQueue = xQueueCreate(64, sizeof(uint32_t));
    txUnstalledSem = xSemaphoreCreateBinary();
    initCocMemoryPool();

    NimBLEDevice::init("ESP32C6_CENTRAL");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);   // maximum TX power (+9 dBm)
    NimBLEDevice::setSecurityAuth(false, true, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_KEYBOARD_ONLY);

    NimBLEScan* pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(&scanCallbacks, false);
    pScan->setActiveScan(true);
    pScan->start(0, false);   // 0 = scan until stopped
}

// loop() connects when the scan finds the peripheral, sends the echoes and
// prints the measurements once per second.
void loop() {
    // Connect when the scan callback found the peripheral (exchange reads and clears the flag atomically).
    if (doConnect.exchange(false)) {
        if (!connectToServer()) {
            NimBLEDevice::getScan()->start(0, false);   // failed: scan again
        }
    }

    // Nothing else to do until the channel is up.
    if (!g_chan.load()) {//!chanUp.load()
        vTaskDelay(pdMS_TO_TICKS(5));
        return;
    }

    // The channel just opened: restart the report timer so "Total time" starts at 0.
    if (resetTimers.exchange(false)) {
        last_time = millis();
        connection_start_time = last_time;
    }

    // 1. Send the queued 4-byte echoes (done here, never inside the callback, to avoid blocking the host task).
    uint32_t id = 0;
    struct ble_l2cap_chan* c = g_chan.load();
    while (c && xQueueReceive(echoQueue, &id, 0) == pdTRUE) {
        struct os_mbuf* tx_mbuf = ble_hs_mbuf_from_flat(&id, sizeof(id));
        if (!tx_mbuf) break;
        int rc = ble_l2cap_send(c, tx_mbuf);
        // These results mean the echo was NOT accepted: free the mbuf and stop for this iteration.
        // (Losing an echo only costs one latency sample.) 0 and ESTALLED mean NimBLE took ownership.
        if (rc == BLE_HS_EBUSY || rc == BLE_HS_ENOTCONN || rc == BLE_HS_EBADDATA) {
            os_mbuf_free_chain(tx_mbuf);
            break;
        }
    }

    // 2. Report the measurements every 1000 ms.
    unsigned long current_time = millis();
    if (current_time - last_time >= 1000) {
        // Read and reset the counters in one atomic step, so nothing is lost while printing.
        uint32_t bytes    = buffer_data_length.exchange(0);
        uint32_t packets  = rx_packets.exchange(0);
        uint32_t loss_sec = packet_loss_per_sec.exchange(0);
        uint32_t loss_tot = total_packet_loss.load();

        float throughput_kps = (bytes * 8.0f) / 1000.0f;   // payload goodput in kbit/s (id bytes excluded)
        last_time += 1000;                                  // keep a fixed 1 s cadence, no drift
        unsigned long experiment_time = current_time - connection_start_time;

        Serial.printf("Total time: %lu | Packets: %lu | Throughput: %.2f kps | Packet Loss per Second: %lu | Total Packet Loss: %lu\n",
                      experiment_time,
                      (unsigned long)packets,
                      throughput_kps,
                      (unsigned long)loss_sec,
                      (unsigned long)loss_tot);
    }

    vTaskDelay(pdMS_TO_TICKS(1));   // give the host task and the idle task some time
}