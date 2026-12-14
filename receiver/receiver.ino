#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ============================================================================
// AuraPing - 辦公桌接收端 (Desk Receiver - 4-Pin RGB Module Edition)
// 開發板：ESP32-C3 SuperMini (USB Type-C 5V 供電，啟用 CDCOnBoot=cdc)
// 硬體接線（四腳 RGB LED 模組）：
//   共同腳 (- / GND) -> GND  （若模組標示為 + / VCC 共陽極，請將下方 RGB_COMMON_ANODE 改為 true）
//   紅光腳 (R)       -> GPIO 5（若模組板載無電阻，請串聯 220Ω）
//   綠光腳 (G)       -> GPIO 4（若模組板載無電阻，請串聯 220Ω）
//   藍光腳 (B)       -> GPIO 6（若模組板載無電阻，請串聯 220Ω）
// ============================================================================

// 若您的四腳 RGB 模組共同腳標示為「+ / VCC / 5V」（共陽極），請改為 true；標示「- / GND」（共陰極）維持 false
#define RGB_COMMON_ANODE false

// 啟用訪客離開防二次誤觸冷卻（3 分鐘內不重複觸發紅燈警告）
#define ENABLE_EXIT_COOLDOWN true

// 硬體腳位定義
constexpr uint8_t LED_RED_PIN   = 5;
constexpr uint8_t LED_GREEN_PIN = 4;
constexpr uint8_t LED_BLUE_PIN  = 6;

// PWM 設定
constexpr uint32_t PWM_FREQ_HZ  = 5000;
constexpr uint8_t  PWM_RES_BITS = 8;

// 時間常數定義（毫秒）
constexpr uint32_t BOOT_SWEEP_MS      = 2400UL;               // 開機七彩自檢流光：2.4 秒
constexpr uint32_t ALERT_DURATION_MS  = 15UL * 1000UL;        // 紅燈動態警告：15 秒
constexpr uint32_t ALERT_BURST_MS     = 3000UL;               // 警報前 3 秒高頻雙閃搶眼提示
constexpr uint32_t EXIT_COOLDOWN_MS   = 3UL * 60UL * 1000UL;  // 防誤觸冷卻：3 分鐘
constexpr uint32_t OFFLINE_TIMEOUT_MS = 35UL * 60UL * 1000UL; // 失聯警示門檻：35 分鐘
constexpr uint32_t DEDUP_WINDOW_MS    = 2000UL;               // 同序號連發去重窗口：2 秒

// 燈效週期設定（毫秒）
constexpr uint32_t STANDBY_HUE_CYCLE_MS    = 12000UL; // 待機極光色相輪轉一圈：12 秒
constexpr uint32_t STANDBY_BREATH_CYCLE_MS = 2800UL;  // 待機呼吸起伏週期：2.8 秒
constexpr uint32_t ALERT_FAST_CYCLE_MS     = 550UL;   // 有人靠近急促紅燈呼吸：0.55 秒
constexpr uint32_t OFFLINE_PULSE_CYCLE_MS  = 2400UL;  // 失聯琥珀橘黃雙閃週期：2.4 秒

// 協定封包定義（與 transmitter.ino 完全一致，無須重燒偵測端）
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
  STATE_STANDBY = 0, // 極光冷色系彩色流光呼吸：正常待機
  STATE_ALERT   = 1, // 高亮急促鮮紅雙閃＋快呼吸：走廊有人靠近（15 秒）
  STATE_OFFLINE = 2  // 鮮明琥珀橘黃雙心跳閃爍：超過 35 分鐘失聯 / 沒電警示
} LightState;

// ISR / Wi-Fi 回呼與主迴圈共享緩衝區
portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool     hasPendingPacket = false;
volatile uint8_t  pendingType      = 0;
volatile uint32_t pendingSeq       = 0;

// 系統狀態追蹤變數
LightState currentState       = STATE_STANDBY;
uint32_t   bootStartMs        = 0;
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

// 單通道伽瑪校正（gamma = 2.0，兼顧高辨識度與低亮度細膩漸變）
uint8_t applyGamma(float normVal) {
  if (normVal <= 0.0f) return 0;
  if (normVal >= 1.0f) return 255;
  float corrected = powf(normVal, 2.0f) * 255.0f;
  int32_t out = lroundf(corrected);
  if (out < 0) out = 0;
  if (out > 255) out = 255;
  return static_cast<uint8_t>(out);
}

// 寫入 RGB 三通道 PWM 佔空比（自動處理共陰極 / 共陽極邏輯）
void setRgbColor(uint8_t redDuty, uint8_t greenDuty, uint8_t blueDuty) {
#if RGB_COMMON_ANODE
  ledcWrite(LED_RED_PIN,   255U - redDuty);
  ledcWrite(LED_GREEN_PIN, 255U - greenDuty);
  ledcWrite(LED_BLUE_PIN,  255U - blueDuty);
#else
  ledcWrite(LED_RED_PIN,   redDuty);
  ledcWrite(LED_GREEN_PIN, greenDuty);
  ledcWrite(LED_BLUE_PIN,  blueDuty);
#endif
}

// HSV 轉 RGB（hueDeg: 0~360, sat: 0~1, val: 0~1），自動套用伽瑪校正
void setHsvColor(float hueDeg, float sat, float val) {
  while (hueDeg < 0.0f)    hueDeg += 360.0f;
  while (hueDeg >= 360.0f) hueDeg -= 360.0f;
  if (sat < 0.0f) sat = 0.0f;
  if (sat > 1.0f) sat = 1.0f;
  if (val < 0.0f) val = 0.0f;
  if (val > 1.0f) val = 1.0f;

  float c = val * sat;
  float x = c * (1.0f - fabsf(fmodf(hueDeg / 60.0f, 2.0f) - 1.0f));
  float m = val - c;

  float r1 = 0.0f, g1 = 0.0f, b1 = 0.0f;
  if (hueDeg < 60.0f) {
    r1 = c; g1 = x; b1 = 0.0f;
  } else if (hueDeg < 120.0f) {
    r1 = x; g1 = c; b1 = 0.0f;
  } else if (hueDeg < 180.0f) {
    r1 = 0.0f; g1 = c; b1 = x;
  } else if (hueDeg < 240.0f) {
    r1 = 0.0f; g1 = x; b1 = c;
  } else if (hueDeg < 300.0f) {
    r1 = x; g1 = 0.0f; b1 = c;
  } else {
    r1 = c; g1 = 0.0f; b1 = x;
  }

  setRgbColor(applyGamma(r1 + m), applyGamma(g1 + m), applyGamma(b1 + m));
}

// 依目前系統狀態更新高辨識度非阻塞式 RGB 燈效
void updateRgbIndicator(uint32_t nowMs) {
  // 開機前 2.4 秒：360 度全彩迎賓自檢流光，確認 R/G/B 三色皆正常運作
  uint32_t sinceBootMs = nowMs - bootStartMs;
  if (sinceBootMs < BOOT_SWEEP_MS && currentState == STATE_STANDBY) {
    float hue = (static_cast<float>(sinceBootMs) / static_cast<float>(BOOT_SWEEP_MS)) * 360.0f;
    setHsvColor(hue, 1.0f, 0.92f);
    return;
  }

  switch (currentState) {
    case STATE_STANDBY: {
      // 【正常待機】極光冷色系豐富彩色輪轉（翠綠 115° <-> 青綠 175° <-> 冰藍 215° <-> 藍紫 265°）
      // 刻意避開正紅與琥珀橘黃色區，使待機、警告、失聯三種狀態一眼就能分辨
      float huePhase = static_cast<float>(nowMs % STANDBY_HUE_CYCLE_MS) / static_cast<float>(STANDBY_HUE_CYCLE_MS);
      float swing    = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * huePhase)); // 0.0 -> 1.0 -> 0.0 平滑往返
      float hueDeg   = 115.0f + swing * 150.0f; // 在 115°(翠綠) ~ 265°(藍紫) 間豐富流轉

      float breathPhase = static_cast<float>(nowMs % STANDBY_BREATH_CYCLE_MS) / static_cast<float>(STANDBY_BREATH_CYCLE_MS);
      float breathWave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * breathPhase));
      float brightness  = 0.22f + 0.68f * breathWave; // 亮度拉升至 22% ~ 90%，色彩鮮明飽滿
      setHsvColor(hueDeg, 1.0f, brightness);
      break;
    }

    case STATE_ALERT: {
      // 【走廊有人靠近】高對比鮮紅警報（前 3 秒高頻雙閃搶眼提醒，後 12 秒全亮度急促鮮紅呼吸）
      uint32_t elapsed = nowMs - alertStartMs;
      if (elapsed < ALERT_BURST_MS) {
        // 每 500ms 內快速雙閃一次滿亮度正紅光，第一時間抓住視覺注意力
        uint32_t sub = elapsed % 500UL;
        bool pulseOn = (sub < 110UL) || (sub >= 190UL && sub < 300UL);
        setRgbColor(pulseOn ? 255 : 18, 0, 0);
      } else {
        float phase = static_cast<float>((elapsed - ALERT_BURST_MS) % ALERT_FAST_CYCLE_MS) /
                      static_cast<float>(ALERT_FAST_CYCLE_MS);
        float wave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * phase));
        uint8_t red = applyGamma(0.20f + 0.80f * wave); // 最高 100% 滿載正紅輸出
        setRgbColor(red, 0, 0);
      }
      break;
    }

    case STATE_OFFLINE: {
      // 【失聯 / 沒電警示】鮮明暖琥珀金黃色「雙心跳脈衝」（與冷色系待機、正紅警告截然不同）
      uint32_t sub = nowMs % OFFLINE_PULSE_CYCLE_MS;
      float env = 0.18f;
      if (sub < 350UL) {
        // 第一下心跳亮起
        float p = static_cast<float>(sub) / 350.0f;
        env = 0.18f + 0.82f * sinf(static_cast<float>(M_PI) * p);
      } else if (sub >= 500UL && sub < 850UL) {
        // 第二下心跳亮起
        float p = static_cast<float>(sub - 500UL) / 350.0f;
        env = 0.18f + 0.82f * sinf(static_cast<float>(M_PI) * p);
      }
      // 純淨暖琥珀金黃色（Hue = 32°，無藍光成分）
      setHsvColor(32.0f, 1.0f, env);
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
    Serial.println("[STATUS] 收到偵測端訊號，已從失聯狀態恢復極光流光待機。");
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
      Serial.printf("[COOLDOWN] 收到 MOTION_ALERT (seq=%lu)，仍在 3 分鐘冷卻期（剩餘 %lu 秒），略過紅燈警報。\n",
                    static_cast<unsigned long>(pktSeq), static_cast<unsigned long>(remainSec));
      return;
    }
#endif

    // 觸發 15 秒高對比鮮紅警告
    currentState       = STATE_ALERT;
    alertStartMs       = nowMs;
    lastAlertTriggerMs = nowMs;
    hasTriggeredAlert  = true;
    Serial.printf("[ALERT] 收到 MOTION_ALERT (seq=%lu)！觸發 15 秒鮮紅警報。\n",
                  static_cast<unsigned long>(pktSeq));
  }
}

void setup() {
  Serial.begin(115200);
  delay(1200); // 等待 USB CDC 序列埠就緒

  // 初始化四腳 RGB LED 模組 PWM 腳位（R=GPIO5, G=GPIO4, B=GPIO6）
  ledcAttach(LED_RED_PIN,   PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_GREEN_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_BLUE_PIN,  PWM_FREQ_HZ, PWM_RES_BITS);
  setRgbColor(0, 0, 0);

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
  Serial.println("AuraPing Desk Receiver (RGB Edition) 已啟動");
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

  uint32_t now = millis();
  bootStartMs       = now;
  lastValidPacketMs = now;
  lastMacPrintMs    = now;
  currentState      = STATE_STANDBY;
}

void loop() {
  uint32_t nowMs = millis();

  // 若收到序列埠任意字元（例如 'm'），立即回覆 MAC Address
  if (Serial.available() > 0) {
    while (Serial.available() > 0) {
      Serial.read();
    }
    Serial.print("Receiver MAC Address: ");
    Serial.println(receiverMacStr);
  }

  // 開機前 30 秒每隔 2 秒補印一次 MAC，確保序列埠監聽穩定擷取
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
    Serial.println("[STATUS] 15 秒動態警告結束，恢復極光彩色流光待機。");
  }

  // 檢查是否超過 35 分鐘未收到任何合法封包
  if (currentState == STATE_STANDBY && (nowMs - lastValidPacketMs) >= OFFLINE_TIMEOUT_MS) {
    currentState = STATE_OFFLINE;
    Serial.println("[WARNING] 超過 35 分鐘未收到偵測端訊號，切換至琥珀金黃雙閃失聯警示！");
  }

  // 非阻塞更新高辨識度 RGB 燈效
  updateRgbIndicator(nowMs);
}
