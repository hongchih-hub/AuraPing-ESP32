#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ============================================================================
// AuraPing - 辦公桌接收端 (Desk Receiver)
// 開發板：ESP32-C3 SuperMini (USB Type-C 5V 供電，啟用 CDCOnBoot=cdc)
// 硬體接線：
//   共陰極紅綠雙色 LED 長腳 (陰極 GND) -> GND
//   紅光腳 (R) 串聯 220Ω 電阻         -> GPIO 5
//   綠光腳 (G) 串聯 220Ω 電阻         -> GPIO 4
// ============================================================================

// 啟用訪客離開防二次誤觸冷卻（3 分鐘內不重複觸發紅燈警告）
#define ENABLE_EXIT_COOLDOWN true

// 硬體腳位定義（請勿更動）
constexpr uint8_t LED_RED_PIN   = 5;
constexpr uint8_t LED_GREEN_PIN = 4;

// PWM 設定
constexpr uint32_t PWM_FREQ_HZ   = 5000;
constexpr uint8_t  PWM_RES_BITS  = 8;
constexpr uint8_t  PWM_MAX_DUTY  = 255;

// 時間常數定義（毫秒）
constexpr uint32_t ALERT_DURATION_MS     = 15UL * 1000UL;       // 紅燈動態警告：15 秒
constexpr uint32_t EXIT_COOLDOWN_MS      = 3UL * 60UL * 1000UL; // 防誤觸冷卻：3 分鐘
constexpr uint32_t OFFLINE_TIMEOUT_MS    = 35UL * 60UL * 1000UL;// 失聯警示門檻：35 分鐘
constexpr uint32_t DEDUP_WINDOW_MS       = 2000UL;              // 同序號連發去重窗口：2 秒

// 呼吸燈週期（毫秒）
constexpr uint32_t STANDBY_CYCLE_MS      = 3000UL; // 綠燈慢呼吸：3.0 秒
constexpr uint32_t ALERT_CYCLE_MS        = 800UL;  // 紅燈急促呼吸：0.8 秒
constexpr uint32_t OFFLINE_CYCLE_MS      = 3500UL; // 琥珀黃燈微弱慢呼吸：3.5 秒

// 協定封包定義（必須與 transmitter.ino 完全一致）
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

typedef enum : uint8_t {
  STATE_STANDBY = 0, // 綠燈呼吸：正常待機
  STATE_ALERT   = 1, // 紅燈呼吸：有人經過警告 15 秒
  STATE_OFFLINE = 2  // 琥珀黃燈呼吸：超過 35 分鐘失聯 / 沒電警示
} LightState;

// ISR / Wi-Fi 回呼與主迴圈共享的緩衝區
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     hasPendingPacket = false;
volatile uint8_t  pendingType      = 0;
volatile uint32_t pendingSeq       = 0;

// 系統狀態追蹤變數
LightState currentState       = STATE_STANDBY;
uint32_t   lastValidPacketMs  = 0;
uint32_t   alertStartMs       = 0;
uint32_t   lastAlertTriggerMs = 0;
bool       hasTriggeredAlert  = false;
uint32_t   lastMotionSeq      = 0;
uint32_t   lastMotionRxMs     = 0;
bool       hasSeenMotionSeq   = false;
uint32_t   lastMacPrintMs     = 0;
uint8_t    macPrintCount      = 0;

String receiverMacStr = "";

// ESP-NOW 接收回呼函式（Arduino-ESP32 3.x / 4.x API 簽章）
void onDataRecv(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len) {
  (void)esp_now_info;
  if (data == nullptr || data_len != sizeof(AuraPacket)) {
    return;
  }

  AuraPacket pkt;
  memcpy(&pkt, data, sizeof(AuraPacket));
  if (pkt.magic != AURA_PACKET_MAGIC) {
    return;
  }
  if (pkt.type != PKT_MOTION_ALERT && pkt.type != PKT_HEARTBEAT_PING) {
    return;
  }

  portENTER_CRITICAL(&rxMux);
  pendingType      = pkt.type;
  pendingSeq       = pkt.seq;
  hasPendingPacket = true;
  portEXIT_CRITICAL(&rxMux);
}

// 計算伽瑪校正後的平滑呼吸亮度（0 ~ 255）
uint8_t computeBreathBrightness(uint32_t nowMs, uint32_t cycleMs, uint8_t minLevel, uint8_t maxLevel) {
  float phase = static_cast<float>(nowMs % cycleMs) / static_cast<float>(cycleMs);
  // 使用餘弦波產生平滑的 0.0 -> 1.0 -> 0.0 呼吸包絡線
  float wave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * phase));
  // 伽瑪校正（gamma = 2.2），讓 LED 低亮度漸變更柔和自然
  float gamma = powf(wave, 2.2f);
  float val   = static_cast<float>(minLevel) + gamma * static_cast<float>(maxLevel - minLevel);
  if (val < 0.0f) val = 0.0f;
  if (val > 255.0f) val = 255.0f;
  return static_cast<uint8_t>(lroundf(val));
}

// 寫入紅綠雙色 LED PWM 佔空比
void setLedColor(uint8_t redDuty, uint8_t greenDuty) {
  ledcWrite(LED_RED_PIN, redDuty);
  ledcWrite(LED_GREEN_PIN, greenDuty);
}

// 依目前系統狀態更新非阻塞式 PWM 呼吸燈效
void updateBreathingLed(uint32_t nowMs) {
  switch (currentState) {
    case STATE_STANDBY: {
      // 綠燈柔和慢呼吸（GPIO 4）
      uint8_t green = computeBreathBrightness(nowMs, STANDBY_CYCLE_MS, 4, 140);
      setLedColor(0, green);
      break;
    }

    case STATE_ALERT: {
      // 紅燈急促呼吸（GPIO 5）
      uint8_t red = computeBreathBrightness(nowMs - alertStartMs, ALERT_CYCLE_MS, 10, 255);
      setLedColor(red, 0);
      break;
    }

    case STATE_OFFLINE: {
      // 琥珀黃燈（GPIO 5 + GPIO 4 混光）：紅光為主搭配適度綠光呈溫暖琥珀黃
      uint8_t level = computeBreathBrightness(nowMs, OFFLINE_CYCLE_MS, 8, 170);
      uint8_t red   = level;
      uint8_t green = static_cast<uint8_t>((static_cast<uint16_t>(level) * 55U) / 100U);
      setLedColor(red, green);
      break;
    }
  }
}

// 處理已接收之合法 ESP-NOW 封包
void processIncomingPackets(uint32_t nowMs) {
  bool     gotPacket = false;
  uint8_t  pktType   = 0;
  uint32_t pktSeq    = 0;

  portENTER_CRITICAL(&rxMux);
  if (hasPendingPacket) {
    gotPacket        = true;
    pktType          = pendingType;
    pktSeq           = pendingSeq;
    hasPendingPacket = false;
  }
  portEXIT_CRITICAL(&rxMux);

  if (!gotPacket) {
    return;
  }

  // 收到任何合法封包即刷新最後連線時間，若處於失聯警示則自動恢復
  lastValidPacketMs = nowMs;
  if (currentState == STATE_OFFLINE) {
    currentState = STATE_STANDBY;
    Serial.println("[STATUS] 收到偵測端訊號，已從失聯狀態恢復正常待機。");
  }

  if (pktType == PKT_HEARTBEAT_PING) {
    Serial.printf("[RX] 收到 HEARTBEAT_PING (seq=%lu)，連線正常。\n", static_cast<unsigned long>(pktSeq));
    return;
  }

  if (pktType == PKT_MOTION_ALERT) {
    // 過濾偵測端連發 3 次造成的同序號重複封包
    if (hasSeenMotionSeq && pktSeq == lastMotionSeq && (nowMs - lastMotionRxMs) < DEDUP_WINDOW_MS) {
      return;
    }
    hasSeenMotionSeq = true;
    lastMotionSeq    = pktSeq;
    lastMotionRxMs   = nowMs;

#if ENABLE_EXIT_COOLDOWN
    if (hasTriggeredAlert && (nowMs - lastAlertTriggerMs) < EXIT_COOLDOWN_MS) {
      uint32_t remainSec = (EXIT_COOLDOWN_MS - (nowMs - lastAlertTriggerMs)) / 1000UL;
      Serial.printf("[COOLDOWN] 收到 MOTION_ALERT (seq=%lu)，仍在 3 分鐘冷卻期（剩餘 %lu 秒），略過閃紅燈。\n",
                    static_cast<unsigned long>(pktSeq), static_cast<unsigned long>(remainSec));
      return;
    }
#endif

    // 觸發 15 秒紅燈呼吸警告
    currentState       = STATE_ALERT;
    alertStartMs       = nowMs;
    lastAlertTriggerMs = nowMs;
    hasTriggeredAlert  = true;
    Serial.printf("[ALERT] 收到 MOTION_ALERT (seq=%lu)！觸發 15 秒紅燈警告。\n",
                  static_cast<unsigned long>(pktSeq));
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500); // 等待 USB CDC 序列埠就緒，確保開機資訊完整輸出

  // 初始化雙色 LED PWM 腳位
  ledcAttach(LED_RED_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_GREEN_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  setLedColor(0, 0);

  // 初始化 Wi-Fi Station 模式與降功耗設定
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);

  // 固定無線頻道並降低發射功率、啟用數據機省電模式以防止晶片過熱
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

  receiverMacStr = WiFi.macAddress();
  Serial.println();
  Serial.println("========================================");
  Serial.println("AuraPing Desk Receiver 已啟動");
  Serial.print("Receiver MAC Address: ");
  Serial.println(receiverMacStr);
  Serial.println("========================================");

  // 初始化 ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW 初始化失敗，即將重啟...");
    delay(2000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onDataRecv);

  // 再次套用防過熱省電設定，確保 ESP-NOW 啟動後生效
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

  lastValidPacketMs = millis();
  lastMacPrintMs    = millis();
  currentState      = STATE_STANDBY;
}

void loop() {
  uint32_t nowMs = millis();

  // 若收到序列埠任意字元（例如 'm' 或換行），立即回覆 MAC Address
  if (Serial.available() > 0) {
    while (Serial.available() > 0) {
      Serial.read();
    }
    Serial.print("Receiver MAC Address: ");
    Serial.println(receiverMacStr);
  }

  // 開機前 30 秒每隔 2 秒補印一次 MAC，確保本機序列埠監聽腳本穩定擷取
  if (macPrintCount < 15 && (nowMs - lastMacPrintMs) >= 2000UL) {
    lastMacPrintMs = nowMs;
    macPrintCount++;
    Serial.print("Receiver MAC Address: ");
    Serial.println(receiverMacStr);
  }

  // 處理收到的 ESP-NOW 封包
  processIncomingPackets(nowMs);

  // 檢查 15 秒紅燈警告是否結束
  if (currentState == STATE_ALERT && (nowMs - alertStartMs) >= ALERT_DURATION_MS) {
    currentState = STATE_STANDBY;
    Serial.println("[STATUS] 15 秒動態警告結束，恢復綠燈待機。");
  }

  // 檢查是否超過 35 分鐘未收到任何合法封包
  if (currentState == STATE_STANDBY && (nowMs - lastValidPacketMs) >= OFFLINE_TIMEOUT_MS) {
    currentState = STATE_OFFLINE;
    Serial.println("[WARNING] 超過 35 分鐘未收到偵測端訊號，切換至琥珀黃燈失聯警示！");
  }

  // 非阻塞更新呼吸燈效
  updateBreathingLed(nowMs);
}
