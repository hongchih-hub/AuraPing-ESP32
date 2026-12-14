#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ============================================================================
// AuraPing - 辦公桌接收端 (Desk Receiver - 雙 PIR 四態架構 + 四腳 RGB 模組升級版)
// 開發板：ESP32-C3 SuperMini (5V Type-C 插電供電，FQBN: esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio)
// 硬體接線（四腳共陰極 RGB LED 模組 GND / R / G / B）：
//   共同腳 (GND / -) -> GND
//   紅光腳 (R)       -> GPIO 5（若模組板載無電阻請串聯 220Ω）
//   綠光腳 (G)       -> GPIO 4（若模組板載無電阻請串聯 220Ω）
//   藍光腳 (B)       -> GPIO 6（若模組板載無電阻請串聯 220Ω）
// ============================================================================

// 硬體腳位定義（請嚴格遵守）
constexpr uint8_t LED_RED_PIN   = 5;
constexpr uint8_t LED_GREEN_PIN = 4;
constexpr uint8_t LED_BLUE_PIN  = 6;

// PWM 參數設定
constexpr uint32_t PWM_FREQ_HZ  = 5000;
constexpr uint8_t  PWM_RES_BITS = 8;

// 時間常數定義（毫秒）— 與雙 AM312 transmitter.ino 完全對齊
constexpr uint32_t MOTION_ALERT_DURATION_MS = 10UL * 1000UL;        // 有人進入：急促鮮紅快閃 10 秒
constexpr uint32_t LOITER_HOLD_DURATION_MS  = 7UL * 1000UL;         // 走廊停留：每次收到維持七彩輪轉 7 秒（偵測端每 4 秒補發）
constexpr uint32_t OFFLINE_TIMEOUT_MS       = 35UL * 60UL * 1000UL; // 失聯／沒電警示門檻：35 分鐘 (2,100,000 ms)

// 燈效週期參數（毫秒）
constexpr uint32_t STANDBY_BREATH_CYCLE_MS  = 2600UL; // 待機鮮明翠綠呼吸週期：2.6 秒
constexpr uint32_t MOTION_FLASH_PERIOD_MS   = 250UL;  // 進入急促鮮紅快閃週期：0.25 秒 (4Hz 高頻強對比閃爍)
constexpr uint32_t LOITER_RAINBOW_CYCLE_MS  = 1800UL; // 停留 360° 全彩七彩霓虹輪轉週期：1.8 秒

// 失聯／等待連線：純暖琥珀金黃恆亮比例（針對四腳 RGB 模組校正綠光比例，呈現純正暖橘黃不偏綠）
constexpr uint8_t OFFLINE_AMBER_RED_DUTY   = 255;
constexpr uint8_t OFFLINE_AMBER_GREEN_DUTY = 110;
constexpr uint8_t OFFLINE_AMBER_BLUE_DUTY  = 0;

// ESP-NOW 固定頻道（須與 transmitter.ino 一致）
constexpr uint8_t ESPNOW_CHANNEL = 1;

// 通訊封包定義（與雙感測器 transmitter.ino 完全一致：5 bytes）
enum MessageType : uint8_t {
  MOTION_ALERT   = 1, // 有人走進辦公室 (A -> C)，觸發急促鮮紅快閃
  HEARTBEAT_PING = 2, // 15 分鐘定時報平安心跳
  LOITER_ALERT   = 3  // 人員停留在走廊超過 5 秒不走，觸發 360° 七彩霓虹輪轉
};

struct __attribute__((packed)) AuraPacket {
  uint8_t  msgType;
  uint32_t bootCount;
};

// 四種高辨識度非阻塞式 RGB 燈效狀態機
enum LedState : uint8_t {
  STATE_STANDBY_GREEN = 0, // 鮮明翠綠呼吸：正常待機
  STATE_MOTION_RED    = 1, // 滿亮度急促鮮紅快閃：有人走進辦公室 (10 秒)
  STATE_LOITER_CYCLE  = 2, // 360° 全彩七彩霓虹輪轉：有人停留走廊不走 (每次維持 7 秒)
  STATE_OFFLINE_AMBER = 3  // 暖琥珀橘黃恆亮：開機等待連線／超過 35 分鐘失聯警示
};

// 接收佇列（避免連發封包在回呼與主迴圈之間遺漏）
constexpr uint8_t RX_QUEUE_SIZE = 8;
portMUX_TYPE        rxMux       = portMUX_INITIALIZER_UNLOCKED;
volatile AuraPacket rxQueue[RX_QUEUE_SIZE];
volatile uint8_t    rxHead = 0;
volatile uint8_t    rxTail = 0;

// 狀態機追蹤變數（開機預設為等待連線之琥珀橘黃恆亮，收到首筆封包即轉翠綠呼吸）
LedState currentState        = STATE_OFFLINE_AMBER;
uint32_t lastValidPacketMs   = 0;
uint32_t motionAlertStartMs  = 0;
uint32_t loiterAnimStartMs   = 0;
uint32_t loiterLastRefreshMs = 0;
uint32_t lastMotionLogMs     = 0;
uint32_t lastLoiterLogMs     = 0;
uint32_t lastHeartbeatLogMs  = 0;
uint32_t lastMacPrintMs      = 0;
uint8_t  macPrintCount       = 0;
int16_t  lastRedDuty         = -1;
int16_t  lastGreenDuty       = -1;
int16_t  lastBlueDuty        = -1;

String receiverMacStr = "";

// ESP-NOW 接收回呼函式（Arduino-ESP32 3.x / 4.x API）
void onDataRecv(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len) {
  (void)esp_now_info;
  if (data == nullptr || data_len != sizeof(AuraPacket)) {
    return;
  }

  AuraPacket pkt;
  memcpy(&pkt, data, sizeof(AuraPacket));
  if (pkt.msgType != MOTION_ALERT &&
      pkt.msgType != HEARTBEAT_PING &&
      pkt.msgType != LOITER_ALERT) {
    return;
  }

  portENTER_CRITICAL(&rxMux);
  uint8_t nextHead = static_cast<uint8_t>((rxHead + 1U) % RX_QUEUE_SIZE);
  if (nextHead != rxTail) {
    rxQueue[rxHead].msgType   = pkt.msgType;
    rxQueue[rxHead].bootCount = pkt.bootCount;
    rxHead                    = nextHead;
  }
  portEXIT_CRITICAL(&rxMux);
}

// 寫入共陰極四腳 RGB 模組之 PWM 佔空比（僅在數值變動時寫入暫存器以降低功耗）
void setRgbPwm(uint8_t redDuty, uint8_t greenDuty, uint8_t blueDuty) {
  if (static_cast<int16_t>(redDuty) != lastRedDuty) {
    ledcWrite(LED_RED_PIN, redDuty);
    lastRedDuty = static_cast<int16_t>(redDuty);
  }
  if (static_cast<int16_t>(greenDuty) != lastGreenDuty) {
    ledcWrite(LED_GREEN_PIN, greenDuty);
    lastGreenDuty = static_cast<int16_t>(greenDuty);
  }
  if (static_cast<int16_t>(blueDuty) != lastBlueDuty) {
    ledcWrite(LED_BLUE_PIN, blueDuty);
    lastBlueDuty = static_cast<int16_t>(blueDuty);
  }
}

// 計算鮮明伽瑪校正呼吸亮度（提高峰值與底亮度，讓待機綠燈更清晰明顯）
uint8_t computeBreathDuty(uint32_t nowMs, uint32_t cycleMs, uint8_t minDuty, uint8_t maxDuty) {
  float phase = static_cast<float>(nowMs % cycleMs) / static_cast<float>(cycleMs);
  float wave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * phase));
  float gamma = powf(wave, 1.8f);
  float val   = static_cast<float>(minDuty) + gamma * static_cast<float>(maxDuty - minDuty);
  if (val < 0.0f) val = 0.0f;
  if (val > 255.0f) val = 255.0f;
  return static_cast<uint8_t>(lroundf(val));
}

// 計算走廊停留警示之 360° 全彩高飽和七彩霓虹輪轉（紅 -> 橙黃 -> 翠綠 -> 青 -> 寶藍 -> 亮紫 -> 洋紅）
void computeRainbowCycle(uint32_t elapsedMs, uint8_t &outRed, uint8_t &outGreen, uint8_t &outBlue) {
  float hueDeg = (static_cast<float>(elapsedMs % LOITER_RAINBOW_CYCLE_MS) /
                  static_cast<float>(LOITER_RAINBOW_CYCLE_MS)) * 360.0f;
  float x = 1.0f - fabsf(fmodf(hueDeg / 60.0f, 2.0f) - 1.0f);

  float r1 = 0.0f, g1 = 0.0f, b1 = 0.0f;
  if (hueDeg < 60.0f) {
    r1 = 1.0f; g1 = x;    b1 = 0.0f;
  } else if (hueDeg < 120.0f) {
    r1 = x;    g1 = 1.0f; b1 = 0.0f;
  } else if (hueDeg < 180.0f) {
    r1 = 0.0f; g1 = 1.0f; b1 = x;
  } else if (hueDeg < 240.0f) {
    r1 = 0.0f; g1 = x;    b1 = 1.0f;
  } else if (hueDeg < 300.0f) {
    r1 = x;    g1 = 0.0f; b1 = 1.0f;
  } else {
    r1 = 1.0f; g1 = 0.0f; b1 = x;
  }

  outRed   = static_cast<uint8_t>(lroundf(powf(r1, 1.8f) * 255.0f));
  outGreen = static_cast<uint8_t>(lroundf(powf(g1, 1.8f) * 255.0f));
  outBlue  = static_cast<uint8_t>(lroundf(powf(b1, 1.8f) * 255.0f));
}

// 處理所有已接收之 ESP-NOW 封包並更新四態狀態機
void processIncomingPackets(uint32_t nowMs) {
  while (true) {
    bool       hasPkt = false;
    AuraPacket pkt    = {0, 0};

    portENTER_CRITICAL(&rxMux);
    if (rxTail != rxHead) {
      pkt.msgType   = rxQueue[rxTail].msgType;
      pkt.bootCount = rxQueue[rxTail].bootCount;
      rxTail        = static_cast<uint8_t>((rxTail + 1U) % RX_QUEUE_SIZE);
      hasPkt        = true;
    }
    portEXIT_CRITICAL(&rxMux);

    if (!hasPkt) {
      break;
    }

    // 收到任何合法封包皆刷新最後連線時間
    lastValidPacketMs = nowMs;

    // 若原本處於等待連線／35 分鐘失聯琥珀黃燈恆亮，收到封包立刻解除失聯狀態
    if (currentState == STATE_OFFLINE_AMBER) {
      currentState = STATE_STANDBY_GREEN;
      Serial.println("[STATUS] 收到偵測端封包，解除琥珀黃燈失聯警示，恢復翠綠呼吸待機。");
    }

    if (pkt.msgType == MOTION_ALERT) {
      // 收到進入警報 (A -> C)：立刻切換至滿亮度急促鮮紅快閃，並重設 10 秒倒數
      currentState       = STATE_MOTION_RED;
      motionAlertStartMs = nowMs;
      if ((nowMs - lastMotionLogMs) >= 250UL || lastMotionLogMs == 0) {
        lastMotionLogMs = nowMs;
        Serial.printf("[ALERT] 收到 MOTION_ALERT (bootCount=%lu) -> 滿亮度急促鮮紅快閃 10 秒！\n",
                      static_cast<unsigned long>(pkt.bootCount));
      }
    } else if (pkt.msgType == LOITER_ALERT) {
      // 收到走廊停留警報：立刻切換至 360° 全彩七彩霓虹輪轉，每次刷新 7 秒維持時間
      if (currentState != STATE_LOITER_CYCLE) {
        currentState      = STATE_LOITER_CYCLE;
        loiterAnimStartMs = nowMs;
      }
      loiterLastRefreshMs = nowMs;
      if ((nowMs - lastLoiterLogMs) >= 250UL || lastLoiterLogMs == 0) {
        lastLoiterLogMs = nowMs;
        Serial.printf("[LOITER] 收到 LOITER_ALERT (bootCount=%lu) -> 360° 全彩七彩輪轉維持 7 秒！\n",
                      static_cast<unsigned long>(pkt.bootCount));
      }
    } else if (pkt.msgType == HEARTBEAT_PING) {
      if ((nowMs - lastHeartbeatLogMs) >= 250UL || lastHeartbeatLogMs == 0) {
        lastHeartbeatLogMs = nowMs;
        Serial.printf("[PING] 收到 HEARTBEAT_PING (bootCount=%lu)，連線與電池狀態正常。\n",
                      static_cast<unsigned long>(pkt.bootCount));
      }
    }
  }
}

// 非阻塞式檢查計時器到期與狀態自動轉換
void updateStateTimeouts(uint32_t nowMs) {
  if (currentState == STATE_MOTION_RED) {
    if ((nowMs - motionAlertStartMs) >= MOTION_ALERT_DURATION_MS) {
      currentState = STATE_STANDBY_GREEN;
      Serial.println("[STATUS] 10 秒急促紅燈結束，自動恢復翠綠呼吸待機。");
    }
  } else if (currentState == STATE_LOITER_CYCLE) {
    if ((nowMs - loiterLastRefreshMs) >= LOITER_HOLD_DURATION_MS) {
      currentState = STATE_STANDBY_GREEN;
      Serial.println("[STATUS] 走廊停留人員已離開（7 秒未再收到停留封包），自動恢復翠綠呼吸待機。");
    }
  }

  // 待機狀態下若超過 35 分鐘未收到任何封包，自動切換為琥珀橘黃恆亮提醒換電池
  if (currentState == STATE_STANDBY_GREEN &&
      (nowMs - lastValidPacketMs) >= OFFLINE_TIMEOUT_MS) {
    currentState = STATE_OFFLINE_AMBER;
    Serial.println("[WARNING] 超過 35 分鐘未收到偵測端封包，切換為琥珀橘黃恆亮失聯警示！");
  }
}

// 依目前狀態輸出高辨識度四腳 RGB 燈號
void renderLedOutput(uint32_t nowMs) {
  switch (currentState) {
    case STATE_STANDBY_GREEN: {
      // 1. 【正常待機】鮮明飽滿純翠綠呼吸（20 ~ 255 滿幅度呼吸，比舊版更清晰明顯）
      uint8_t greenDuty = computeBreathDuty(nowMs, STANDBY_BREATH_CYCLE_MS, 20, 255);
      setRgbPwm(0, greenDuty, 0);
      break;
    }

    case STATE_MOTION_RED: {
      // 2. 【有人走進辦公室】100% 滿亮度急促正紅 4Hz 高頻快閃
      uint32_t elapsed = nowMs - motionAlertStartMs;
      bool     flashOn = ((elapsed % MOTION_FLASH_PERIOD_MS) < (MOTION_FLASH_PERIOD_MS / 2UL));
      setRgbPwm(flashOn ? 255 : 0, 0, 0);
      break;
    }

    case STATE_LOITER_CYCLE: {
      // 3. 【有人停在走廊不走】360° 全彩七彩霓虹輪轉（R + G + B 三色豐富流暢循環）
      uint8_t redDuty = 0, greenDuty = 0, blueDuty = 0;
      computeRainbowCycle(nowMs - loiterAnimStartMs, redDuty, greenDuty, blueDuty);
      setRgbPwm(redDuty, greenDuty, blueDuty);
      break;
    }

    case STATE_OFFLINE_AMBER: {
      // 4. 【未連線／偵測端沒電失聯】高辨識度純暖琥珀橘黃恆亮（恆亮不閃，一眼區分）
      setRgbPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY, OFFLINE_AMBER_BLUE_DUTY);
      break;
    }
  }
}

void setup() {
  // 降溫關鍵 1：將 RISC-V CPU 時脈由 160MHz 降至 Wi-Fi 最低穩定頻率 80MHz
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(1200); // 等待 USB CDC 序列埠就緒

  // 初始化四腳 RGB 模組 PWM 通道（R=GPIO5, G=GPIO4, B=GPIO6），開機先做 1.2 秒快速 RGB 三色自檢再進入等待連線黃燈
  ledcAttach(LED_RED_PIN,   PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_GREEN_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_BLUE_PIN,  PWM_FREQ_HZ, PWM_RES_BITS);
  setRgbPwm(255, 0, 0); delay(250);
  setRgbPwm(0, 255, 0); delay(250);
  setRgbPwm(0, 0, 255); delay(250);
  setRgbPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY, OFFLINE_AMBER_BLUE_DUTY);

  // 初始化 Wi-Fi Station 模式並固定通訊頻道
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  receiverMacStr = WiFi.macAddress();
  Serial.println();
  Serial.println("========================================");
  Serial.println("AuraPing Desk Receiver 已啟動（雙 PIR 四態 + 四腳 RGB 升級版）");
  Serial.print("Receiver MAC Address: ");
  Serial.println(receiverMacStr);
  Serial.printf("CPU Frequency: %lu MHz\n", static_cast<unsigned long>(getCpuFrequencyMhz()));
  Serial.println("========================================");

  // 啟動 ESP-NOW
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW 初始化失敗，2 秒後自動重啟...");
    delay(2000);
    ESP.restart();
  }
  esp_now_register_recv_cb(onDataRecv);

  // 降溫關鍵 2：降回 8.5dBm 並開啟無連線 ESP-NOW 間歇休眠（每 100ms 喚醒監聽 55ms、休息 45ms）
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
  esp_err_t intvErr = esp_wifi_connectionless_module_set_wake_interval(100);
  esp_err_t winErr  = esp_now_set_wake_window(55);
  Serial.printf("[PM] 無連線射頻間歇省電設定: interval=%d, window=%d\n", intvErr, winErr);

  uint32_t bootNowMs = millis();
  lastValidPacketMs  = bootNowMs;
  lastMacPrintMs     = bootNowMs;
  currentState       = STATE_OFFLINE_AMBER;
}

void loop() {
  uint32_t nowMs = millis();

  // 序列埠互動指令：輸入 1 / 2 / 3 / 4 可即時測試四種 RGB 燈效，其他字元回傳 MAC
  if (Serial.available() > 0) {
    char cmd = static_cast<char>(Serial.read());
    while (Serial.available() > 0) {
      char extra = static_cast<char>(Serial.read());
      if (cmd == '\r' || cmd == '\n') {
        cmd = extra;
      }
    }
    if (cmd == '1') {
      currentState      = STATE_STANDBY_GREEN;
      lastValidPacketMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 1：鮮明翠綠呼吸（正常待機）");
    } else if (cmd == '2') {
      currentState       = STATE_MOTION_RED;
      motionAlertStartMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 2：滿亮度急促鮮紅快閃（10 秒後自動回綠燈）");
    } else if (cmd == '3') {
      currentState        = STATE_LOITER_CYCLE;
      loiterAnimStartMs   = nowMs;
      loiterLastRefreshMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 3：360° 全彩七彩霓虹輪轉（7 秒後自動回綠燈）");
    } else if (cmd == '4') {
      currentState = STATE_OFFLINE_AMBER;
      Serial.println("[TEST] 手動切換至狀態 4：失聯暖琥珀橘黃恆亮（收到真實封包即自動恢復）");
    } else {
      Serial.print("Receiver MAC Address: ");
      Serial.println(receiverMacStr);
    }
  }

  // 開機前 30 秒每 2 秒自動印出一次 MAC Address
  if (macPrintCount < 15 && (nowMs - lastMacPrintMs) >= 2000UL) {
    lastMacPrintMs = nowMs;
    macPrintCount++;
    Serial.print("Receiver MAC Address: ");
    Serial.println(receiverMacStr);
  }

  // 非阻塞式處理封包、狀態計時與 RGB PWM 燈效輸出
  processIncomingPackets(nowMs);
  updateStateTimeouts(nowMs);
  renderLedOutput(nowMs);

  // 降溫關鍵 3：以 50Hz 更新燈效並讓出 CPU 進入 FreeRTOS Idle 休眠
  delay(20);
}
