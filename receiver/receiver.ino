#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ============================================================================
// AuraPing - 辦公桌接收端 (Desk Receiver)
// 開發板：ESP32-C3 SuperMini (5V Type-C 插電供電，FQBN: esp32:esp32:esp32c3:CDCOnBoot=cdc)
// 硬體接線（請勿更動）：
//   5mm 共陰極紅綠雙色 LED 長腳 (共陰極) -> GND
//   紅光腳 (R) 串聯 220Ω 限流電阻        -> GPIO 5
//   綠光腳 (G) 串聯 220Ω 限流電阻        -> GPIO 4
// ============================================================================

// 硬體腳位定義（請嚴格遵守，勿更改腳位）
constexpr uint8_t LED_RED_PIN   = 5;
constexpr uint8_t LED_GREEN_PIN = 4;

// PWM 參數設定
constexpr uint32_t PWM_FREQ_HZ  = 5000;
constexpr uint8_t  PWM_RES_BITS = 8;

// 時間常數定義（毫秒）
constexpr uint32_t MOTION_ALERT_DURATION_MS = 10UL * 1000UL;       // 急促紅燈快閃持續時間：10 秒
constexpr uint32_t LOITER_HOLD_DURATION_MS  = 7UL * 1000UL;        // 收到停留封包維持變色時間：7 秒
constexpr uint32_t OFFLINE_TIMEOUT_MS       = 35UL * 60UL * 1000UL;// 失聯／沒電警示門檻：35 分鐘 (2,100,000 ms)

// 燈效週期參數（毫秒）
constexpr uint32_t STANDBY_BREATH_CYCLE_MS  = 3000UL; // 綠燈柔和慢呼吸週期：3.0 秒
constexpr uint32_t MOTION_FLASH_PERIOD_MS   = 250UL;  // 急促紅燈快閃週期：0.25 秒 (4Hz 高頻閃爍)
constexpr uint32_t LOITER_COLOR_CYCLE_MS    = 1500UL; // 紅->黃->綠->黃->紅 變色循環週期：1.5 秒

// 黃燈恆亮混色比例（琥珀黃固定輸出，恆亮不閃）
constexpr uint8_t OFFLINE_AMBER_RED_DUTY   = 255;
constexpr uint8_t OFFLINE_AMBER_GREEN_DUTY = 180;

// ESP-NOW 固定頻道（須與 transmitter.ino 一致）
constexpr uint8_t ESPNOW_CHANNEL = 1;

// 通訊封包定義（須與 transmitter.ino 完全一致）
enum MessageType : uint8_t {
  MOTION_ALERT   = 1, // 有人走進辦公室，觸發急促紅燈
  HEARTBEAT_PING = 2, // 15 分鐘定時報平安心跳
  LOITER_ALERT   = 3  // 人員停留在走廊不走，觸發紅綠黃變色循環
};

struct __attribute__((packed)) AuraPacket {
  uint8_t  msgType;
  uint32_t bootCount;
};

// 四種非阻塞式 PWM 燈效狀態機
enum LedState : uint8_t {
  STATE_STANDBY_GREEN = 0, // 綠燈柔和呼吸：正常待機
  STATE_MOTION_RED    = 1, // 急促紅燈快閃：有人走進辦公室 (10 秒)
  STATE_LOITER_CYCLE  = 2, // 紅->黃->綠->黃->紅 循環變色：有人停留走廊 (每次維持 7 秒)
  STATE_OFFLINE_AMBER = 3  // 黃燈恆亮：超過 35 分鐘失聯／沒電警示
};

// 接收佇列（避免連發封包在回呼與主迴圈之間遺漏）
constexpr uint8_t RX_QUEUE_SIZE = 8;
portMUX_TYPE      rxMux         = portMUX_INITIALIZER_UNLOCKED;
volatile AuraPacket rxQueue[RX_QUEUE_SIZE];
volatile uint8_t    rxHead = 0;
volatile uint8_t    rxTail = 0;

// 狀態機追蹤變數（開機預設為失聯／等待連線黃燈恆亮，收到首筆封包即轉綠燈呼吸）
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

// 寫入共陰極紅綠雙色 LED 之 PWM 佔空比 (僅在數值變動時寫入硬體暫存器以降低匯流排功耗)
void setLedPwm(uint8_t redDuty, uint8_t greenDuty) {
  if (static_cast<int16_t>(redDuty) != lastRedDuty) {
    ledcWrite(LED_RED_PIN, redDuty);
    lastRedDuty = static_cast<int16_t>(redDuty);
  }
  if (static_cast<int16_t>(greenDuty) != lastGreenDuty) {
    ledcWrite(LED_GREEN_PIN, greenDuty);
    lastGreenDuty = static_cast<int16_t>(greenDuty);
  }
}

// 計算伽瑪校正後的平滑呼吸亮度（供綠燈待機慢呼吸使用）
uint8_t computeBreathDuty(uint32_t nowMs, uint32_t cycleMs, uint8_t minDuty, uint8_t maxDuty) {
  float phase = static_cast<float>(nowMs % cycleMs) / static_cast<float>(cycleMs);
  float wave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * phase));
  float gamma = powf(wave, 2.2f);
  float val   = static_cast<float>(minDuty) + gamma * static_cast<float>(maxDuty - minDuty);
  if (val < 0.0f) val = 0.0f;
  if (val > 255.0f) val = 255.0f;
  return static_cast<uint8_t>(lroundf(val));
}

// 線性插值輔助函式
uint8_t lerpDuty(uint8_t startVal, uint8_t endVal, float t) {
  float val = static_cast<float>(startVal) + (static_cast<float>(endVal) - static_cast<float>(startVal)) * t;
  if (val < 0.0f) val = 0.0f;
  if (val > 255.0f) val = 255.0f;
  return static_cast<uint8_t>(lroundf(val));
}

// 計算停留警示之「純紅 -> 琥珀黃 -> 純綠 -> 琥珀黃 -> 純紅」平滑循環混色（週期 1.5 秒）
void computeLoiterColor(uint32_t elapsedMs, uint8_t &outRed, uint8_t &outGreen) {
  // 將 1.5 秒週期均分為 4 段連續過渡：
  //   第 0 段: 純紅 (255, 0)     -> 琥珀黃 (255, 180)
  //   第 1 段: 琥珀黃 (255, 180) -> 純綠 (0, 255)
  //   第 2 段: 純綠 (0, 255)     -> 琥珀黃 (255, 180)
  //   第 3 段: 琥珀黃 (255, 180) -> 純紅 (255, 0)
  float cyclePos = (static_cast<float>(elapsedMs % LOITER_COLOR_CYCLE_MS) /
                    static_cast<float>(LOITER_COLOR_CYCLE_MS)) * 4.0f;
  int   segment  = static_cast<int>(cyclePos);
  float localT   = cyclePos - static_cast<float>(segment);

  switch (segment) {
    case 0:
      outRed   = lerpDuty(255, 255, localT);
      outGreen = lerpDuty(0, 180, localT);
      break;
    case 1:
      outRed   = lerpDuty(255, 0, localT);
      outGreen = lerpDuty(180, 255, localT);
      break;
    case 2:
      outRed   = lerpDuty(0, 255, localT);
      outGreen = lerpDuty(255, 180, localT);
      break;
    default:
      outRed   = lerpDuty(255, 255, localT);
      outGreen = lerpDuty(180, 0, localT);
      break;
  }
}

// 處理所有已接收之 ESP-NOW 封包並更新狀態機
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

    // 若原本處於 35 分鐘失聯黃燈恆亮，收到封包立刻解除失聯狀態
    if (currentState == STATE_OFFLINE_AMBER) {
      currentState = STATE_STANDBY_GREEN;
      Serial.println("[STATUS] 重新收到偵測端封包，解除黃燈失聯警示，恢復正常待機。");
    }

    if (pkt.msgType == MOTION_ALERT) {
      // 收到進入警報：立刻切換至急促紅燈快閃，並重設 10 秒倒數
      currentState       = STATE_MOTION_RED;
      motionAlertStartMs = nowMs;
      if ((nowMs - lastMotionLogMs) >= 250UL || lastMotionLogMs == 0) {
        lastMotionLogMs = nowMs;
        Serial.printf("[ALERT] 收到 MOTION_ALERT (bootCount=%lu) -> 急促紅燈快閃 10 秒！\n",
                      static_cast<unsigned long>(pkt.bootCount));
      }
    } else if (pkt.msgType == LOITER_ALERT) {
      // 收到停留警報：立刻切換至紅->黃->綠連續變色循環，每次刷新 7 秒維持時間
      if (currentState != STATE_LOITER_CYCLE) {
        currentState      = STATE_LOITER_CYCLE;
        loiterAnimStartMs = nowMs;
      }
      loiterLastRefreshMs = nowMs;
      if ((nowMs - lastLoiterLogMs) >= 250UL || lastLoiterLogMs == 0) {
        lastLoiterLogMs = nowMs;
        Serial.printf("[LOITER] 收到 LOITER_ALERT (bootCount=%lu) -> 紅黃綠循環變色維持 7 秒！\n",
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
      Serial.println("[STATUS] 10 秒急促紅燈結束，自動恢復綠燈柔和呼吸。");
    }
  } else if (currentState == STATE_LOITER_CYCLE) {
    if ((nowMs - loiterLastRefreshMs) >= LOITER_HOLD_DURATION_MS) {
      currentState = STATE_STANDBY_GREEN;
      Serial.println("[STATUS] 走廊停留人員已離開（7 秒未再收到停留封包），自動恢復綠燈柔和呼吸。");
    }
  }

  // 待機狀態下若超過 35 分鐘未收到任何封包，自動切換為黃燈恆亮提醒換電池
  if (currentState == STATE_STANDBY_GREEN &&
      (nowMs - lastValidPacketMs) >= OFFLINE_TIMEOUT_MS) {
    currentState = STATE_OFFLINE_AMBER;
    Serial.println("[WARNING] 超過 35 分鐘未收到任何封包，切換至黃燈恆亮（偵測端沒電／失聯警示）！");
  }
}

// 依目前狀態非阻塞式輸出對應 PWM 燈效
void renderLedOutput(uint32_t nowMs) {
  switch (currentState) {
    case STATE_STANDBY_GREEN: {
      // 1. 【綠燈柔和呼吸】正常待機（GPIO 4 慢速漸亮漸暗）
      uint8_t greenDuty = computeBreathDuty(nowMs, STANDBY_BREATH_CYCLE_MS, 5, 160);
      setLedPwm(0, greenDuty);
      break;
    }

    case STATE_MOTION_RED: {
      // 2. 【急促紅燈快閃】有人要來辦公室（GPIO 5 高頻率急促閃爍）
      uint32_t elapsed = nowMs - motionAlertStartMs;
      bool     flashOn = ((elapsed % MOTION_FLASH_PERIOD_MS) < (MOTION_FLASH_PERIOD_MS / 2UL));
      setLedPwm(flashOn ? 255 : 0, 0);
      break;
    }

    case STATE_LOITER_CYCLE: {
      // 3. 【紅 -> 黃 -> 綠 連續變色循環】有人停在走廊不走（GPIO 5 與 GPIO 4 動態混色循環）
      uint8_t redDuty   = 0;
      uint8_t greenDuty = 0;
      computeLoiterColor(nowMs - loiterAnimStartMs, redDuty, greenDuty);
      setLedPwm(redDuty, greenDuty);
      break;
    }

    case STATE_OFFLINE_AMBER: {
      // 4. 【黃燈恆亮】偵測端沒電／失聯警示（固定比例混出琥珀黃光，恆亮不閃）
      setLedPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY);
      break;
    }
  }
}

void setup() {
  // 降溫關鍵 1：將 RISC-V CPU 時脈由 160MHz 降至 Wi-Fi 最低穩定頻率 80MHz
  setCpuFrequencyMhz(80);

  Serial.begin(115200);
  delay(1200); // 等待 USB CDC 序列埠就緒以確保開機資訊完整印出

  // 初始化雙色 LED PWM 通道，開機預設先點亮黃燈恆亮（等待偵測端連線）
  ledcAttach(LED_RED_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttach(LED_GREEN_PIN, PWM_FREQ_HZ, PWM_RES_BITS);
  setLedPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY);

  // 初始化 Wi-Fi Station 模式並固定通訊頻道
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  receiverMacStr = WiFi.macAddress();
  Serial.println();
  Serial.println("========================================");
  Serial.println("AuraPing Desk Receiver 已啟動（低溫省電版）");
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

  // 降溫關鍵 2：接收端僅需收訊與回短 ACK，降回 8.5dBm 並開啟無連線 ESP-NOW 間歇休眠
  // 每 100ms 喚醒監聽 55ms、關閉射頻休息 45ms（偵測端 3 連發跨度 60ms 保證命中不漏接）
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

  // 序列埠互動指令：支援免等 35 分鐘即時測試四種燈效與真實無線恢復，其他字元回傳 MAC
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
      Serial.println("[TEST] 手動切換至狀態 1：綠燈柔和慢呼吸（正常待機）");
    } else if (cmd == '2') {
      currentState       = STATE_MOTION_RED;
      motionAlertStartMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 2：急促紅燈快閃（10 秒後自動回綠燈）");
    } else if (cmd == '3') {
      currentState        = STATE_LOITER_CYCLE;
      loiterAnimStartMs   = nowMs;
      loiterLastRefreshMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 3：紅->黃->綠連續變色循環（7 秒後自動回綠燈）");
    } else if (cmd == '4') {
      currentState = STATE_OFFLINE_AMBER;
      Serial.println("[TEST] 手動切換至狀態 4：失聯黃燈恆亮（一收到偵測端真實封包即自動恢復！）");
    } else {
      Serial.print("Receiver MAC Address: ");
      Serial.println(receiverMacStr);
    }
  }

  // 開機前 30 秒每 2 秒自動印出一次 MAC Address，確保自動燒錄配對流程穩定讀取
  if (macPrintCount < 15 && (nowMs - lastMacPrintMs) >= 2000UL) {
    lastMacPrintMs = nowMs;
    macPrintCount++;
    Serial.print("Receiver MAC Address: ");
    Serial.println(receiverMacStr);
  }

  // 非阻塞式處理封包、狀態計時與 PWM 燈效輸出
  processIncomingPackets(nowMs);
  updateStateTimeouts(nowMs);
  renderLedOutput(nowMs);

  // 降溫關鍵 3：以 50Hz 更新燈效並讓出 CPU 進入 FreeRTOS Idle 休眠，消除無硬體 FPU 之 100% 浮點空轉發熱
  delay(20);
}
