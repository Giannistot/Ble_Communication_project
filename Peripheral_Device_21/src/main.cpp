#include <Arduino.h>
#include <NimBLEDevice.h>
#include "esp_timer.h"
//#include "host/ble_gap.h"
#include <atomic>
#include <cmath>
//#include <climits>

#define SERVICE_UUID            "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
#define CHARACTERISTIC_UUID     "54bbb94b-b2e8-44b4-82cf-94bf26d02f9d"
#define ACK_CHARACTERISTIC_UUID "11111111-2222-3333-4444-555555555555"

// Sliding Window size (in-flight packets without ACK)
#define WINDOW 10

// Deadlock recovery timeout (safe even for Coded PHY S=8 & larger CONN_INTERVAL)
#define ACK_TIMEOUT_MS 2000

// PHY level -> 1: 1M (1Mbps), 2: 2M (2Mbps), 3: Coded S=2 (500kbps), 4: Coded S=8 (125kbps)
#define PHY_LEVEL 1

// Total packet size in bytes (first 4 bytes = uint32_t packet_id, rest = payload)
#define DATA_SIZE 238

// Real-Time QoS Deadlines (RTT thresholds in microseconds)
#define DEADLINE_STRICT_US 50000U   // 50 ms  - Real-Time Sports / IMU Control
#define DEADLINE_WBAN_US   125000U  // 125 ms - IEEE 802.15.6 Medical WBAN

uint8_t dummy_data_full[DATA_SIZE];
int64_t timestamps_log[4096] = {0};

uint32_t packet_id = 0;

// Shared control state between NimBLE callbacks and loop()
std::atomic<uint32_t> last_acked_id(0);
std::atomic<bool>     streaming(false);
std::atomic<bool>     reset_stats_timer(false);
std::atomic<uint32_t> last_ack_time(0);

// Per-second RTT statistics (integer-only inside critical section for minimal overhead)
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

// Variables accessed exclusively by loop()
unsigned long stream_start_time = 0;
unsigned long last_print_time   = 0;
uint32_t total_expired_50       = 0;
uint32_t total_expired_125      = 0;

static NimBLEServer* pServer             = nullptr;
NimBLECharacteristic* pCharacteristic    = nullptr;
NimBLECharacteristic* pAckCharacteristic = nullptr;

static inline void resetSecStatsUnsafe() {
    secStats.count     = 0;
    secStats.sum_us    = 0;
    secStats.sum_sq_us = 0;
    secStats.min_us    = UINT32_MAX;
    secStats.max_us    = 0;
    secStats.exp_50    = 0;
    secStats.exp_125   = 0;
}

//--------- Callback του ACK characteristic (Write No Response από το Central) ---------
class ackCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo) override {
        int64_t end_time = esp_timer_get_time();

        NimBLEAttValue rx_data = pChar->getValue();
        if (rx_data.length() != sizeof(uint32_t)) {
            return;
        }

        uint32_t received_id;
        memcpy(&received_id, rx_data.data(), sizeof(uint32_t));

        // Application-Layer Handshake: READY (id == 0) από τον Central
        if (received_id == 0) {
            streaming.store(false);
            packet_id = 0;
            last_acked_id.store(0);
            last_ack_time.store((uint32_t)millis());
            memset(timestamps_log, 0, sizeof(timestamps_log));

            portENTER_CRITICAL(&statsMux);
            resetSecStatsUnsafe();
            portEXIT_CRITICAL(&statsMux);

            reset_stats_timer.store(true);
            streaming.store(true); // Πάντα τελευταίο (memory release barrier)
            return;
        }

        if (!streaming.load()) {
            return;
        }

        if (received_id > last_acked_id.load()) {
            last_acked_id.store(received_id);
        }
        last_ack_time.store((uint32_t)millis());

        int64_t start_time = timestamps_log[received_id % 4096];
        if (start_time > 0 && end_time >= start_time) {
            uint32_t rtt_us = (uint32_t)(end_time - start_time);

            // Σύντομη ατομική ενημέρωση όλων των στατιστικών μαζί (μόνο ακέραιες πράξεις)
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
};

//--------- Callback του data characteristic (Subscribe / Unsubscribe) ---------
class dataCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo, uint16_t subValue) override {
        if (subValue & 1) {
            Serial.println(">>> Central subscribed, waiting for READY signal...");
        } else {
            streaming.store(false);
            Serial.println(">>> Central unsubscribed, transmission stopped.");
        }
    }
};

//--------- Callback του Server ---------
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

        if (rc != 0) {
            Serial.printf(">>> Failed to send PHY request. Error: %d\n", rc);
        }
    }

    void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
        streaming.store(false);
        Serial.printf(">>> Device %d disconnected. Reason code: %d.\n", connInfo.getConnHandle(), reason);
        NimBLEDevice::startAdvertising();
    }

    void onPhyUpdate(NimBLEConnInfo& connInfo, uint8_t txPhy, uint8_t rxPhy) override {
        Serial.printf(">>> [PERIPHERAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }
};

void setup() {
    Serial.begin(921600);
    Serial.println("Starting NimBLE Server...");

    NimBLEDevice::init("First_NimBle_21");
    NimBLEDevice::setSecurityAuth(false, true, true);
    NimBLEDevice::setSecurityPasskey(123456);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
    NimBLEDevice::setMTU(517);

    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new serverCallbacks());

    NimBLEService* pService = pServer->createService(SERVICE_UUID);

    pCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID, NIMBLE_PROPERTY::NOTIFY);
    pCharacteristic->setCallbacks(new dataCallbacks());

    pAckCharacteristic = pService->createCharacteristic(ACK_CHARACTERISTIC_UUID, NIMBLE_PROPERTY::WRITE_NR);
    pAckCharacteristic->setCallbacks(new ackCallbacks());

    memset(dummy_data_full, 0, sizeof(dummy_data_full));
    for (size_t i = 4; i < sizeof(dummy_data_full); i++) {
        if (i % 3 == 0)      dummy_data_full[i] = 175;
        else if (i % 3 == 1) dummy_data_full[i] = 217;
        else                 dummy_data_full[i] = 33;
    }

    pServer->start();

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->enableScanResponse(true);

    // Advertising interval: 144 * 0.625ms = 90ms
    pAdvertising->setMinInterval(144);
    pAdvertising->setMaxInterval(144);
    pAdvertising->start();
}

void loop() {
    if (!streaming.load()) {
        delay(1);
        return;
    }

    unsigned long now = millis();

    // Αρχικοποίηση χρονόμετρου & αθροιστών μόλις έρθει το READY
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

            // Δειγματική τυπική απόκλιση (N - 1, ίδια με STDEV.S στο Excel)
            if (snap.count > 1) {
                double sum_sq_diff = (double)snap.sum_sq_us - ((double)snap.sum_us * (double)snap.sum_us) / n;
                if (sum_sq_diff < 0.0) sum_sq_diff = 0.0; // προστασία από στρογγυλοποίηση
                std_rtt_ms = sqrt(sum_sq_diff / (n - 1.0)) / 1000.0;
            }
        }

        unsigned long experiment_time = now - stream_start_time;

        Serial.printf("Total time: %lu | ACKs: %lu | Avg: %.2f ms | Std: %.2f ms | Min: %.2f ms | Max: %.2f ms | Exp>50ms: %lu (%.1f%%) | Exp>125ms: %lu | TotExp50: %lu | TotExp125: %lu\n",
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

    // Υπολογισμός πακέτων εν πτήσει (ασφαλής έναντι unsigned underflow)
    uint32_t acked     = last_acked_id.load();
    uint32_t in_flight = (packet_id >= acked) ? (packet_id - acked) : 0;

    // Deadlock recovery αν χαθεί ACK και μείνει γεμάτο το παράθυρο
    if (in_flight >= WINDOW && ((uint32_t)now - last_ack_time.load()) > ACK_TIMEOUT_MS) {
        last_acked_id.store(packet_id);
        last_ack_time.store((uint32_t)now);
        in_flight = 0;
    }

    // Application-Layer Sliding Window Flow Control
    if (in_flight < WINDOW) {
        uint32_t next_packet_id = packet_id + 1;
        memcpy(dummy_data_full, &next_packet_id, sizeof(next_packet_id));
        pCharacteristic->setValue(dummy_data_full, sizeof(dummy_data_full));

        timestamps_log[next_packet_id % 4096] = esp_timer_get_time();

        bool success = pCharacteristic->notify();
        if (success) {
            packet_id = next_packet_id;
        } else {
            delay(1);
        }
    } else {
        delay(1);
    }
}