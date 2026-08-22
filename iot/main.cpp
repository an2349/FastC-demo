#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"
#include "esp_timer.h"

// =================== CẤU HÌNH IP/WIFI ===================
const char* ssid     = "B-LINK_404D";
const char* password = "888888888";
const char* serverIP = "192.168.16.128";
const uint16_t serverPort = 9999;

#define NODE_ID      0x01
#define TARGET_HZ    50
#define MAX_SUBCARRIERS 64
const unsigned long SEND_INTERVAL_MS = 1000 / TARGET_HZ; // 20ms
const unsigned long PING_INTERVAL_MS = 15;                // Mồi mạng mỗi 15ms

// =============== FASTC2 WIRE V2: khớp include/fastc/wire.h ===============
#pragma pack(push, 1)
typedef struct {
    uint8_t  magic[2];
    uint8_t  version;
    uint8_t  node_id;
    uint32_t seq;
    uint64_t t_device_ns;
    uint16_t n_subcarriers;
    uint16_t bandwidth_mhz;
    int8_t   rssi_dbm;
    uint8_t  agc_gain;
    uint8_t  antenna_idx;
    uint8_t  flags;
    uint8_t  tx_mac[6];
    uint8_t  reserved[2];
} csi_header_v2_t;            // 32 bytes

typedef struct {
    csi_header_v2_t header;
    int16_t iq[MAX_SUBCARRIERS][2]; // [real, imag], little-endian trên ESP32
} fastc_v2_packet_t;          // 32 + 64*4 = 288 bytes
#pragma pack(pop)

static_assert(sizeof(csi_header_v2_t) == 32, "FastC2 wire header must be 32 bytes");
static_assert(sizeof(fastc_v2_packet_t) == 288, "64-subcarrier frame must be 288 bytes");

// =================== BIẾN TOÀN CỤC ===================
WiFiUDP csiUdp;
WiFiUDP probeUdp;
fastc_v2_packet_t pkt;
uint32_t global_seq = 0;
unsigned long lastSendTime = 0;
unsigned long lastPingTime = 0;
unsigned long lastReconnectTime = 0;
uint16_t dnsProbeId = 1;
bool wifiWasConnected = false;

// Bộ đếm Stats theo dõi qua Serial Monitor
uint32_t cb_cnt = 0;
uint32_t sent_cnt = 0;

// Bộ đệm Snapshot chống xung đột luồng
volatile bool csi_new_data = false;
uint16_t temp_n_subcarriers = 0;
uint16_t temp_bandwidth_mhz = 20;
int8_t temp_rssi_dbm = 0;
uint64_t temp_device_ns = 0;
uint8_t temp_tx_mac[6] = {};
int16_t temp_iq[MAX_SUBCARRIERS][2] = {};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void csi_callback(void* ctx, wifi_csi_info_t* info);

// Gửi truy vấn DNS A hợp lệ cho "example.com". Bản cũ chỉ gửi một byte 0x00
// tới cổng 53 nên router thường bỏ im lặng, không tạo frame phản hồi để ESP
// đo CSI. Câu hỏi cố định được DNS proxy cache, còn transaction ID thay đổi.
void send_dns_probe() {
    uint8_t query[] = {
        0x00, 0x00,             // transaction ID, điền bên dưới
        0x01, 0x00,             // standard query, recursion desired
        0x00, 0x01,             // QDCOUNT = 1
        0x00, 0x00,             // ANCOUNT = 0
        0x00, 0x00,             // NSCOUNT = 0
        0x00, 0x00,             // ARCOUNT = 0
        0x07, 'e','x','a','m','p','l','e',
        0x03, 'c','o','m', 0x00,
        0x00, 0x01,             // QTYPE = A
        0x00, 0x01              // QCLASS = IN
    };
    const uint16_t id = dnsProbeId++;
    query[0] = (uint8_t)(id >> 8);
    query[1] = (uint8_t)(id & 0xff);
    const IPAddress dns = WiFi.dnsIP(0);
    probeUdp.beginPacket(dns, 53);
    probeUdp.write(query, sizeof(query));
    probeUdp.endPacket();
}

void drain_probe_responses() {
    uint8_t discard[96];
    for (int packetLen = probeUdp.parsePacket(); packetLen > 0;
         packetLen = probeUdp.parsePacket()) {
        while (packetLen > 0) {
            const int want = packetLen > (int)sizeof(discard)
                                 ? (int)sizeof(discard) : packetLen;
            const int n = probeUdp.read(discard, want);
            if (n <= 0) break;
            packetLen -= n;
        }
    }
}

void enable_csi() {
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_promiscuous(true);

    wifi_csi_config_t csi_cfg = {
        .lltf_en           = true,
        .htltf_en          = true,
        .stbc_htltf2_en    = false,
        .ltf_merge_en      = true,
        .channel_filter_en = false,
        .manu_scale        = false,
        .shift             = false,
    };
    esp_wifi_set_csi_config(&csi_cfg);
    esp_wifi_set_csi_rx_cb(csi_callback, NULL);
    esp_wifi_set_csi(true);
}

void reopen_udp_sockets() {
    csiUdp.stop();
    probeUdp.stop();
    csiUdp.begin(random(1024, 32767));
    probeUdp.begin(random(32768, 65535));
}

// =================== CSI CALLBACK (HÀM GỐC NHẬN DỮ LIỆU) ===================
void csi_callback(void* ctx, wifi_csi_info_t* info) {
    if (!info || !info->buf || info->len <= 0) return;
    if (info->first_word_invalid) return;

    portENTER_CRITICAL(&mux);
    cb_cnt++;
    int n = info->len / 2;
    if (n > MAX_SUBCARRIERS) n = MAX_SUBCARRIERS;
    if (n <= 0) {
        portEXIT_CRITICAL(&mux);
        return;
    }

    const int8_t* buf = (const int8_t*)info->buf;
    for (int i = 0; i < n; i++) {
        // ESP-IDF cung cấp từng cặp [imag, real]; FastC2 nhận [real, imag].
        temp_iq[i][0] = (int16_t)buf[i * 2 + 1];
        temp_iq[i][1] = (int16_t)buf[i * 2];
    }
    temp_n_subcarriers = (uint16_t)n;
    temp_bandwidth_mhz = info->rx_ctrl.cwb ? 40 : 20;
    temp_rssi_dbm = info->rx_ctrl.rssi;
    temp_device_ns = (uint64_t)esp_timer_get_time() * 1000ULL;
    memcpy(temp_tx_mac, info->mac, sizeof(temp_tx_mac));
    csi_new_data = true;
    portEXIT_CRITICAL(&mux);
}

// =================== SETUP ===================
void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.printf("\n=== CSI Sender ESP32-S3 Arduino NODE=0x%02X ===\n", NODE_ID);
    Serial.printf("FastC2 wire v2: header=%u max_frame=%u bytes\n",
                  (unsigned)sizeof(csi_header_v2_t),
                  (unsigned)sizeof(fastc_v2_packet_t));

    // 1. Kết nối WiFi
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);
    Serial.print("Connecting to WiFi");
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println("\nWiFi Connected!");
    Serial.print("IP Address: "); Serial.println(WiFi.localIP());
    Serial.print("Gateway IP: "); Serial.println(WiFi.gatewayIP());

    // 2. KÍCH HOẠT PROMISCUOUS MODE + CSI
    enable_csi();
    Serial.println("CSI + Promiscuous Mode Initialized.");

    // 3. Socket CSI và socket probe bắt buộc tách riêng. Phản hồi DNS được
    // drain liên tục để không làm đầy hàng đợi UDP/pbuf.
    reopen_udp_sockets();
    wifiWasConnected = true;
}

// =================== LOOP ===================
void loop() {
    unsigned long currentMillis = millis();

    const bool connected = WiFi.status() == WL_CONNECTED;
    if (!connected) {
        if (wifiWasConnected) {
            wifiWasConnected = false;
            portENTER_CRITICAL(&mux);
            csi_new_data = false;
            portEXIT_CRITICAL(&mux);
            Serial.println("[WIFI] Disconnected; waiting to reconnect...");
        }
        if (currentMillis - lastReconnectTime >= 2000) {
            lastReconnectTime = currentMillis;
            WiFi.reconnect();
        }
        delay(10);
        return;
    }
    if (!wifiWasConnected) {
        enable_csi();
        reopen_udp_sockets();
        wifiWasConnected = true;
        Serial.print("[WIFI] Reconnected, IP: ");
        Serial.println(WiFi.localIP());
    }

    drain_probe_responses();

    // LUỒNG 1: Bắn UDP mồi sang Gateway (Router) mỗi 15ms để ép tạo traffic sinh ra CSI
    if (currentMillis - lastPingTime >= PING_INTERVAL_MS) {
        lastPingTime = currentMillis;

        send_dns_probe();
    }

    // LUỒNG 2: Đóng gói và gửi dữ liệu chuẩn lên Server đúng tần suất 50Hz (20ms)
    if (currentMillis - lastSendTime >= SEND_INTERVAL_MS) {
        lastSendTime = currentMillis;

        portENTER_CRITICAL(&mux);
        bool has_data = csi_new_data;
        if (has_data) {
            // FastC2 wire v2 dùng little-endian cho các trường số và IQ.
            memset(&pkt, 0, sizeof(pkt));
            pkt.header.magic[0]       = 'F';
            pkt.header.magic[1]       = 'C';
            pkt.header.version        = 2;
            pkt.header.node_id        = NODE_ID;
            pkt.header.seq            = global_seq++;
            pkt.header.t_device_ns    = temp_device_ns;
            pkt.header.n_subcarriers  = temp_n_subcarriers;
            pkt.header.bandwidth_mhz  = temp_bandwidth_mhz;
            pkt.header.rssi_dbm       = temp_rssi_dbm;
            pkt.header.agc_gain       = 0; // Arduino CSI API không công bố AGC ổn định
            pkt.header.antenna_idx    = 0;
            pkt.header.flags          = 0; // không fragment, không khai LOS
            memcpy(pkt.header.tx_mac, temp_tx_mac, sizeof(pkt.header.tx_mac));
            memcpy(pkt.iq, temp_iq,
                   (size_t)temp_n_subcarriers * sizeof(pkt.iq[0]));

            csi_new_data = false;
        }
        portEXIT_CRITICAL(&mux);

        // Chỉ gửi đi khi có dữ liệu CSI thực tế từ gói mồi mạng
        if (has_data) {
            const size_t frame_len = sizeof(csi_header_v2_t) +
                                     (size_t)pkt.header.n_subcarriers * 4U;
            csiUdp.beginPacket(serverIP, serverPort);
            csiUdp.write((const uint8_t*)&pkt, frame_len);
            if (csiUdp.endPacket()) {
                sent_cnt++;
            }
        }
    }

    // LUỒNG 3: In thông số Stats lên Serial Monitor mỗi 5 giây
    static unsigned long lastStatsTime = 0;
    if (currentMillis - lastStatsTime >= 5000) {
        lastStatsTime = currentMillis;
        Serial.printf("--- Uptime: %lus | CB_CSI=%u SENT_UDP=%u RATE=%.1fHz ---\n",
                      currentMillis / 1000, cb_cnt, sent_cnt, (float)sent_cnt / (currentMillis / 1000.0));
        if (cb_cnt == 0) {
            Serial.println("[WARNING] NO CSI CALLBACK! Check router or antenna!");
        }
    }
}
