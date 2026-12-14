#include <Arduino.h>
#include <NimBLEDevice.h>
#include "esp_timer.h"
#include "esp_log.h"
//#include "host/ble_gap.h"
#include <atomic>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define SERVICE_UUID "2e75afd8-1981-4b3c-b5f5-256539a37d3f"
#define CHARACTERISTIC_UUID "54bbb94b-b2e8-44b4-82cf-94bf26d02f9d"
#define ACK_CHARACTERISTIC_UUID "11111111-2222-3333-4444-555555555555"

//Maximum number of packet in flight (without receive ack). Try 1, 5, 10, 20.
//build_flags = 
//    -D CONFIG_BT_NIMBLE_ACL_BUF_COUNT=30 (default os 24)
//Window should be equal to (CONFIG_BT_NIMBLE_ACL_BUF_COUNT -4) max value
//If we want bigger window without packet loss , we should change CONFIG_BT_NIMBLE_ACL_BUF_COUNT from platformio.
//both central and peripheral
#define WINDOW 10

//Print latency only every N packets. Serial.printf on every ACK causes blocking.
//the NimBLE host task (115200 baud) and reduces throughput.
#define LATENCY_PRINT_EVERY 50

//If no ACK arrives for a certain number of ms while the window is full, we break the deadlock.
#define ACK_TIMEOUT_MS 1000

//Select value of phy level 1:1M (1Mbps), 2:2M(2Mbps), 3:Coded_2 (500kbps), 4:Coded_8 (125kbps)
#define PHY_LEVEL 1

#define DATA_SIZE 238

uint8_t dummy_data_full[DATA_SIZE];
int64_t timestamps_log[4096] = {0};

uint32_t packet_id = 0;
std::atomic<uint32_t> last_acked_id(0);

volatile bool deviceConnected = false;
volatile bool subscribed = false;
std::atomic<bool> streaming(false);
std::atomic<unsigned long> last_ack_time(0);


struct LatSample { uint32_t id; int64_t rtt_us; };
static QueueHandle_t latQueue = nullptr;


static NimBLEServer* pServer;
NimBLECharacteristic* pCharacteristic = NULL;
NimBLECharacteristic* pAckCharacteristic = NULL;

//---------Callback του ACK characteristic (Write No Response από το Central)---------
class ackCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo) override {
        int64_t end_time = esp_timer_get_time();

        NimBLEAttValue rx_data = pChar->getValue();
        if (rx_data.length() == sizeof(uint32_t)) {
            uint32_t received_id;
            memcpy(&received_id, rx_data.data(), sizeof(uint32_t));

            if (subscribed && received_id == 0) {            
                packet_id = 0;
                last_acked_id = 0;
                last_ack_time = millis();
                memset(timestamps_log, 0, sizeof(timestamps_log));
                streaming = true;              
                return;
            }

            if (received_id > last_acked_id.load()) {
                last_acked_id = received_id;
            }
            last_ack_time = millis();

            int64_t start_time = timestamps_log[received_id % 4096];

            if (start_time > 0 && (received_id % LATENCY_PRINT_EVERY) == 0 && latQueue) {
                LatSample sample;
                sample.id = received_id;
                sample.rtt_us = end_time - start_time;
                xQueueSend(latQueue, &sample, 0);
            }
        }
    }
};

//---------Callback του data characteristic: ξέρουμε πότε το Central έκανε subscribe---------
class dataCallbacks : public NimBLECharacteristicCallbacks {
    void onSubscribe(NimBLECharacteristic* pChar, NimBLEConnInfo& connInfo, uint16_t subValue) override {
        if (subValue & 1) { // notifications ενεργοποιήθηκαν
            packet_id = 0;
            last_acked_id = 0;
            last_ack_time = millis();
            memset(timestamps_log, 0, sizeof(timestamps_log));
            subscribed = true; 
            Serial.println(">>> Central subscribed, starting transmission");
        } else {
            subscribed = false;
            streaming = false;
        }
    }
};

//---------Callback του Server---------
class serverCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
        deviceConnected = true;
        Serial.println(">>> Device connected.");
        //Serial.printf("Conn interval: %u units (x1.25ms)\n", connInfo.getConnInterval());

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
        deviceConnected = false;
        subscribed = false;
        streaming = false;
        Serial.printf(">>> Device %d disconnected. Reason code: %d.\n", connInfo.getConnHandle(), reason);
        NimBLEDevice::startAdvertising();
    }

    void onPhyUpdate(NimBLEConnInfo& connInfo, uint8_t txPhy, uint8_t rxPhy) override{
        Serial.printf(">>> [PERIPHERAL CONFIRMATION] PHY Updated! TX PHY: %d | RX PHY: %d\n", txPhy, rxPhy);
    }
};

void setup() {
    Serial.begin(921600);
    Serial.print("Starting NimBle Server...\n");

    NimBLEDevice::init("First_NimBle_21");
    NimBLEDevice::setSecurityAuth(false, true , true);
    NimBLEDevice::setSecurityPasskey(123456);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);

    NimBLEDevice::setMTU(517);

    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new serverCallbacks);

    NimBLEService* pService = pServer->createService(SERVICE_UUID);

    pCharacteristic = pService->createCharacteristic(CHARACTERISTIC_UUID,
                                                     NIMBLE_PROPERTY::NOTIFY);
    pCharacteristic->setCallbacks(new dataCallbacks());

    // Χαρακτηριστικό λήψης ACK (Write No Response)
    pAckCharacteristic = pService->createCharacteristic(ACK_CHARACTERISTIC_UUID,
                                                        NIMBLE_PROPERTY::WRITE_NR);
    pAckCharacteristic->setCallbacks(new ackCallbacks());

    memset(dummy_data_full, 0, sizeof(dummy_data_full));

    for (int i = 4; i < sizeof(dummy_data_full); i++) {
        if (i % 3 == 0)      dummy_data_full[i] = 175;
        else if (i % 3 == 1) dummy_data_full[i] = 217;
        else                 dummy_data_full[i] = 33;
    }

    latQueue = xQueueCreate(128, sizeof(LatSample));
    
    pServer->start();

    NimBLEAdvertising* pAdvertising = NimBLEDevice::getAdvertising();
    pAdvertising->addServiceUUID(SERVICE_UUID);
    pAdvertising->enableScanResponse(true);

    // advertising interval 144*0.625 = 90ms
    pAdvertising->setMinInterval(144);
    pAdvertising->setMaxInterval(144);

    pAdvertising->start();
}

void loop() {
    if (!subscribed || !streaming) {
        delay(1); // Give time to the idle task 
        return;
    }
    
    LatSample s;
    while (xQueueReceive(latQueue, &s, 0) == pdTRUE) {
        Serial.printf("ID: %lu | Latency: %.2f ms\n",
                      (unsigned long)s.id, s.rtt_us / 1000.0f);
    }

    // Determine the current number of unacknowledged packets (in-flight) 
    // to apply backpressure if the sliding window is full.
    uint32_t in_flight = packet_id - last_acked_id.load();

    // Safety: if an ACK is lost and the window remains full, unblock it
    if (in_flight >= WINDOW && (millis() - last_ack_time.load()) > ACK_TIMEOUT_MS) {
        last_acked_id = packet_id;
        last_ack_time = millis();
        in_flight = 0;
    }
    /*
    * Application-Layer Flow Control (Sliding Window Mechanism)
    * Checks if the number of unacknowledged packets (in_flight) is below the 
    * maximum allowed WINDOW size. If capacity exists, it constructs the packet 
    * (Sequence ID + Dummy Payload), logs the exact transmission time for latency 
    * tracking, and sends it via BLE notification. 
    * If the window is full, it triggers CPU yielding (delay) to allow the underlying 
    * NimBLE FreeRTOS tasks to process incoming ACKs and clear the buffer.
    */
    if (in_flight < WINDOW) {
        //packet_id++;
        uint32_t next_packet_id = packet_id + 1;
        memcpy(dummy_data_full, &next_packet_id, sizeof(next_packet_id));
        pCharacteristic->setValue(dummy_data_full, sizeof(dummy_data_full));

        timestamps_log[next_packet_id % 4096] = esp_timer_get_time();

        bool success = pCharacteristic->notify();

        if(success)
        {
            packet_id = next_packet_id;
        }
        else {
            delay(1);
        }
        //pCharacteristic->notify();
    } else {
        delay(1); 
    }
}
