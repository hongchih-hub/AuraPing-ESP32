#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>

// ============================================================================
// AuraPing - 走廊偵測端 (Corridor Transmitter)
// 開發板：ESP32-C3 SuperMini (3 節 AA 電池 4.5V 接 5V 與 GND，啟用 CDCOnBoot=cdc)
// 硬體接線：
//   AM312 PIR VCC -> 3V3
//   AM312 PIR GND -> GND
//   AM312 PIR OUT -> GPIO 3
// ============================================================================

// 硬體腳位定義（請勿更動）
constexpr uint8_t PIR_PIN = 3;

// 接收端真實 MAC Address（已由本機自動擷取並寫入：C8:DA:29:BF:78:B0）
uint8_t receiverMacAddress[] = {0xC8, 0xDA, 0x29, 0xBF, 0x78, 0xB0};

// 時間與重試參數定義
constexpr uint64_t HEARTBEAT_INTERVAL_SEC = 900ULL;                     // 15 分鐘定時喚醒報平安
constexpr uint64_t HEARTBEAT_INTERVAL_US  = HEARTBEAT_INTERVAL_SEC * 1000000ULL;
constexpr uint8_t  PACKET_BURST_COUNT     = 3;                          // 每次喚醒連發 3 次封包確保送達
constexpr uint32_t TX_TIMEOUT_MS          = 100UL;                      // 單次 ESP-NOW 發送等待上限
constexpr uint32_t BURST_GAP_MS           = 25UL;                       // 連發間隔
constexpr uint32_t PIR_POLL_INTERVAL_MS   = 50UL;                       // 等待 GPIO 3 回落 LOW 之輪詢間隔

// 協定封包定義（必須與 receiver.ino 完全一致）
constexpr uint32_t AURA_PACKET_MAGIC = 0x41555241UL; // "AURA"
constexpr uint8_t  ESPNOW_CHANNEL    = 1;

typedef enum : uint8_t {
  PKT_MOTION_ALERT   = 1,
  PKT_HEARTBEAT_PING = 2
} PacketType;

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t  type;
  uint32_t seq;
} AuraPacket;

// 跨深度休眠保留之封包序號
RTC_DATA_ATTR uint32_t packetSeq = 0;

volatile bool txDone = false;

// ESP-NOW 發送完成回呼函式（Arduino-ESP32 3.x / 4.x API 簽章）
void onDataSent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  (void)status;
  txDone = true;
}

// 連發 3 次 ESP-NOW 封包並等待每筆送出完成
void sendBurstPackets(PacketType type) {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    return;
  }
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    esp_now_deinit();
    return;
  }

  packetSeq++;
  AuraPacket pkt;
  pkt.magic = AURA_PACKET_MAGIC;
  pkt.type  = static_cast<uint8_t>(type);
  pkt.seq   = packetSeq;

  for (uint8_t i = 0; i < PACKET_BURST_COUNT; i++) {
    txDone = false;
    esp_err_t err = esp_now_send(receiverMacAddress, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
    if (err == ESP_OK) {
      uint32_t startMs = millis();
      while (!txDone && (millis() - startMs) < TX_TIMEOUT_MS) {
        delay(2);
      }
    }
    if (i + 1 < PACKET_BURST_COUNT) {
      delay(BURST_GAP_MS);
    }
  }

  // 發送完畢立即關閉無線射頻模組，極致省電且零發熱
  esp_now_deinit();
  esp_wifi_stop();
  WiFi.mode(WIFI_OFF);
}

// 進入極致省電深度休眠（支援 GPIO 3 高電位喚醒與 15 分鐘定時喚醒）
void enterDeepSleep() {
  // 必須等 AM312 輸出腳 GPIO 3 變回 LOW 才能休眠，避免高電位準位觸發立即重複喚醒
  while (digitalRead(PIR_PIN) == HIGH) {
    delay(PIR_POLL_INTERVAL_MS);
  }

  esp_sleep_enable_timer_wakeup(HEARTBEAT_INTERVAL_US);
  esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(1ULL << PIR_PIN, ESP_GPIO_WAKEUP_GPIO_HIGH);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  pinMode(PIR_PIN, INPUT_PULLDOWN);

  esp_sleep_wakeup_cause_t wakeupCause = esp_sleep_get_wakeup_cause();

  if (wakeupCause == ESP_SLEEP_WAKEUP_GPIO) {
    // 有人經過：連發 3 次 MOTION_ALERT 封包
    Serial.println("[TX] GPIO 3 喚醒：發送 MOTION_ALERT (3x)");
    sendBurstPackets(PKT_MOTION_ALERT);
  } else if (wakeupCause == ESP_SLEEP_WAKEUP_TIMER) {
    // 15 分鐘定時器喚醒：連發 3 次 HEARTBEAT_PING 報平安封包
    Serial.println("[TX] 15 分鐘定時喚醒：發送 HEARTBEAT_PING (3x)");
    sendBurstPackets(PKT_HEARTBEAT_PING);
  } else {
    // 首次上電或手動 Reset：連發 3 次 HEARTBEAT_PING 建立初始連線
    Serial.println("[TX] 首次開機：發送 HEARTBEAT_PING (3x)");
    sendBurstPackets(PKT_HEARTBEAT_PING);
  }

  enterDeepSleep();
}

void loop() {
  // 深度休眠不會執行到此處
}
