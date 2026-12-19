#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

// ============================================================================
// AuraPing - 走廊偵測端 (Corridor Transmitter)
// 開發板：ESP32-C3 SuperMini (3 節 AA 電池 4.5V 接 5V 與 GND，FQBN: esp32:esp32:esp32c3:CDCOnBoot=cdc)
// 硬體接線（T 字型背靠背雙 AM312 方向判別，中間有不透光隔板，請勿更動腳位）：
//   電池盒電源：正極 -> 5V、負極 -> 原生 GND（嚴禁接至軟體 GND）
//   兩顆 AM312 電源共用：VCC -> 3V3、GND -> GPIO 4（軟體專用假 GND）
//   外側感測器 A (朝走廊外側，抓來客)     OUT -> GPIO 2
//   內側感測器 C (朝辦公室門口，抓離開停留) OUT -> GPIO 3
// ============================================================================

// 硬體腳位定義（請嚴格遵守，勿更改腳位）
constexpr uint8_t SENSOR_A_PIN = 2; // 外側感測器 A（朝走廊外側）
constexpr uint8_t SENSOR_C_PIN = 3; // 內側感測器 C（朝辦公室門口）
constexpr uint8_t PIR_GND_PIN  = 4; // 兩顆 AM312 專用軟體 GND，嚴禁接電池負極

// 接收端真實 MAC Address（由本機自動燒錄流程讀取接收端後自動寫入）
uint8_t receiverMacAddress[] = {0xC8, 0xDA, 0x29, 0xBF, 0x78, 0xB0};

// 深度休眠與時間判別參數定義
constexpr uint64_t HEARTBEAT_INTERVAL_SEC    = 900ULL;                     // 15 分鐘 (900 秒) 定時喚醒
constexpr uint64_t HEARTBEAT_INTERVAL_US     = HEARTBEAT_INTERVAL_SEC * 1000000ULL;
constexpr uint32_t ENTRY_WINDOW_MAX_MS       = 4000UL;                     // A -> C 進入判定最大時間差：4000 ms（放寬以捕捉慢步）
constexpr uint32_t OUTGOING_MIN_WATCH_MS     = 3500UL;                     // C 先觸發（外出）至少維持清醒監看：3.5 秒
constexpr uint32_t POST_ENTRY_IGNORE_MS      = 3500UL;                     // 進入後前 3.5 秒視為原本經過尾波，不列入停留判定
constexpr uint32_t LOITER_TRIGGER_DELAY_MS   = 6000UL;                     // 進入滿 6 秒（無縫銜接 6 秒紅燈）若已偵測到離場後新動作即切換七彩輪轉
constexpr uint32_t LOITER_RESEND_INTERVAL_MS = 3000UL;                     // 停留期間每隔 3 秒補發一次 LOITER_ALERT
constexpr uint32_t MAX_EVENT_MONITOR_MS      = 60000UL;                    // 單次事件最長持續監測上限：60 秒（防卡死）
constexpr uint32_t QUIET_BEFORE_SLEEP_MS     = 5500UL;                     // 連續 5.5 秒雙感測器皆 LOW 才視為離開並休眠（安全涵蓋 AM312 2.5~3 秒重置間隙）
constexpr uint8_t  ALERT_BURST_COUNT         = 3;                          // MOTION_ALERT 與 HEARTBEAT_PING 連發 3 次
constexpr uint32_t BURST_INTERVAL_MS         = 30UL;                       // 連發間隔：30 ms
constexpr uint32_t TX_WAIT_TIMEOUT_MS        = 80UL;                       // 單筆 ESP-NOW 發送回呼等待上限
constexpr uint32_t POLL_INTERVAL_MS          = 5UL;                        // 邊緣偵測取樣間隔

// ESP-NOW 固定頻道（須與 receiver.ino 一致）
constexpr uint8_t ESPNOW_CHANNEL = 1;

// 通訊封包定義（須與 receiver.ino 完全一致）
enum MessageType : uint8_t {
  MOTION_ALERT   = 1, // 有人走進辦公室，觸發急促紅燈
  HEARTBEAT_PING = 2, // 15 分鐘定時報平安心跳
  LOITER_ALERT   = 3  // 人員停留在走廊不走，觸發紅綠黃變色循環
};

struct __attribute__((packed)) AuraPacket {
  uint8_t  msgType;
  uint32_t bootCount;
};

// 跨深度休眠保留之喚醒計數器
RTC_DATA_ATTR uint32_t bootCount = 0;

volatile bool txCallbackDone = false;

// ESP-NOW 發送完成回呼函式（Arduino-ESP32 3.x / 4.x API）
void onDataSent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) {
  (void)tx_info;
  (void)status;
  txCallbackDone = true;
}

// 取得保證非零的毫秒時間戳（避免與代表未設定的 0 混淆）
uint32_t getNonZeroMillis() {
  uint32_t now = millis();
  return (now == 0UL) ? 1UL : now;
}

// 短暫開啟射頻發送指定次數之 AuraPacket，發送後立即關閉 Wi-Fi 節省電池電力
void sendAuraPackets(MessageType msgType, uint8_t repeatCount) {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(false, true);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    WiFi.mode(WIFI_OFF);
    return;
  }
  // 初始化 ESP-NOW 後將發射功率設為最大 (19.5 dBm)，強化走廊穿牆訊號穩定度
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_now_register_send_cb(onDataSent);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);
  peerInfo.channel = ESPNOW_CHANNEL;
  peerInfo.encrypt = false;
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    esp_now_deinit();
    WiFi.mode(WIFI_OFF);
    return;
  }

  AuraPacket pkt;
  pkt.msgType   = static_cast<uint8_t>(msgType);
  pkt.bootCount = bootCount;

  for (uint8_t i = 0; i < repeatCount; i++) {
    txCallbackDone = false;
    esp_err_t err  = esp_now_send(receiverMacAddress, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
    if (err == ESP_OK) {
      uint32_t waitStart = millis();
      while (!txCallbackDone && (millis() - waitStart) < TX_WAIT_TIMEOUT_MS) {
        delay(1);
      }
    }
    if (i + 1 < repeatCount) {
      delay(BURST_INTERVAL_MS);
    }
  }

  esp_now_deinit();
  esp_wifi_stop();
  WiFi.mode(WIFI_OFF);
}

// 設定雙 GPIO (GPIO 2 與 GPIO 3) 高電位喚醒與 15 分鐘定時喚醒，並進入深度休眠
void enterCorridorDeepSleep() {
  // 深度休眠期間鎖定 GPIO 4 維持輸出 LOW，避免腳位浮接造成 AM312 斷電無法喚醒
  gpio_hold_en(static_cast<gpio_num_t>(PIR_GND_PIN));
  gpio_deep_sleep_hold_en();
  const uint64_t wakeupPinMask = (1ULL << SENSOR_A_PIN) | (1ULL << SENSOR_C_PIN);
  esp_sleep_enable_timer_wakeup(HEARTBEAT_INTERVAL_US);
  esp_sleep_enable_gpio_wakeup_on_hp_periph_powerdown(wakeupPinMask, ESP_GPIO_WAKEUP_GPIO_HIGH);
  Serial.println("[SLEEP] 走廊已淨空，進入 Deep Sleep 深度休眠。");
  Serial.flush();
  esp_deep_sleep_start();
}

// GPIO 喚醒後執行之高頻進出方向判別與停留偵測狀態機
void runCorridorMonitorLoop(uint64_t wakeupPinStatus) {
  uint32_t sessionStartMs   = getNonZeroMillis();
  uint32_t quietStartMs     = sessionStartMs;
  uint32_t outgoingWatchMs  = 0;

  // 記錄硬體喚醒來源是否為外側感測器 A，解決快步經過在喚醒 0.35 秒內雙腳同時為 HIGH 的漏接問題
  bool     wokeByA          = (wakeupPinStatus & (1ULL << SENSOR_A_PIN)) != 0ULL;

  // 以 LOW 作為初始前態，確保喚醒當下已處於 HIGH 的感測器能被正確捕捉為第一個上升緣
  int      prevA            = LOW;
  int      prevC            = LOW;
  uint32_t t_A              = 0; // 外側感測器 A 最新上升緣時間戳（0 代表尚未觸發或已重設）
  uint32_t t_C              = 0; // 內側感測器 C 最新上升緣時間戳

  bool     entryConfirmed          = false;
  bool     postEntryMotionDetected = false; // 進入 3.5 秒後是否偵測到「新的」停留動作（過濾正常離開尾波）
  bool     isLoitering             = false;
  uint32_t entryConfirmedMs        = 0;
  uint32_t lastLoiterSentMs        = 0;
  uint32_t lastRisingEdgeMs        = 0;

  while (true) {
    uint32_t nowMs = getNonZeroMillis();
    int      currA = digitalRead(SENSOR_A_PIN);
    int      currC = digitalRead(SENSOR_C_PIN);

    bool risingA = (prevA == LOW && currA == HIGH);
    bool risingC = (prevC == LOW && currC == HIGH);
    prevA        = currA;
    prevC        = currC;

    if (risingA) {
      t_A              = nowMs;
      lastRisingEdgeMs = nowMs;
      Serial.printf("[EDGE] 外側感測器 A (GPIO 2) 上升緣 @ %lu ms\n", static_cast<unsigned long>(t_A));
    }

    if (risingC) {
      t_C              = nowMs;
      lastRisingEdgeMs = nowMs;
      Serial.printf("[EDGE] 內側感測器 C (GPIO 3) 上升緣 @ %lu ms\n", static_cast<unsigned long>(t_C));

      // 進入事件判定：檢查 A -> C 時間差（若由外側 A 喚醒且首輪雙腳同時 HIGH，亦視為有效快步進入）
      bool validOrder = (t_C > t_A) || (wokeByA && t_C == t_A);
      if (!isLoitering && t_A != 0UL && validOrder && (t_C - t_A) <= ENTRY_WINDOW_MAX_MS) {
        uint32_t dt = t_C - t_A;
        Serial.printf("[ENTRY] 偵測到進入方向 A -> C (dt=%lu ms)！連發 3 次 MOTION_ALERT\n",
                      static_cast<unsigned long>(dt));
        sendAuraPackets(MOTION_ALERT, ALERT_BURST_COUNT);

        // 重設 t_A = 0 並啟動／刷新停留監測計時
        t_A                     = 0UL;
        entryConfirmed          = true;
        postEntryMotionDetected = false;
        entryConfirmedMs        = getNonZeroMillis();
        sessionStartMs          = entryConfirmedMs; // 單次進入事件最長持續監測 60 秒起算點

        // 發送封包耗時約 100ms，更新當下腳位狀態與安靜計時起點
        nowMs        = entryConfirmedMs;
        currA        = digitalRead(SENSOR_A_PIN);
        currC        = digitalRead(SENSOR_C_PIN);
        prevA        = currA;
        prevC        = currC;
        quietStartMs = nowMs;
      } else if (!entryConfirmed && t_A == 0UL) {
        // 外出方向（GPIO 3 先觸發）：不發送警報，但維持清醒至少監看 3.5 秒以防緊跟在後的來客漏接
        outgoingWatchMs = nowMs;
        Serial.println("[EXIT] 內側 C 先觸發（外出方向），不發警報，維持清醒監看後續交錯來客...");
      }
    }

    // 首輪後清除喚醒旗標，後續皆以實際時間差判別
    wokeByA = false;

    // 只要任一感測器為 HIGH 或剛出現新觸發，即重設安靜計時器
    if (currA == HIGH || currC == HIGH || risingA || risingC) {
      quietStartMs = nowMs;
    }

    // 過濾進入當下的第一波尾波：只有在進入超過 3.5 秒後出現「新的上升緣」，才認定人員真的還在走廊逗留
    if (entryConfirmed && (nowMs - entryConfirmedMs) >= POST_ENTRY_IGNORE_MS) {
      if (risingA || risingC) {
        postEntryMotionDetected = true;
      }
    }

    // 停留持續警示迴圈：確認進入滿 6 秒（無縫銜接 6 秒紅燈）且確實偵測到進入 3.5 秒後的新動作，才發送 LOITER_ALERT
    if (entryConfirmed) {
      uint32_t sinceEntryMs = nowMs - entryConfirmedMs;
      if (sinceEntryMs >= LOITER_TRIGGER_DELAY_MS) {
        bool stillPresent = false;
        if (!isLoitering) {
          // 首次進入彩燈：必須有進入 3.5 秒後的新動作（或滿 6 秒仍持續為 HIGH），徹底避免正常經過誤亮彩燈
          stillPresent = postEntryMotionDetected || (currA == HIGH) || (currC == HIGH);
        } else {
          // 已在彩燈狀態：只要感測器仍為 HIGH 或有新動作，就持續每 3 秒續命
          stillPresent = (currA == HIGH) || (currC == HIGH) || (lastRisingEdgeMs > lastLoiterSentMs);
        }
        if (stillPresent && (!isLoitering || (nowMs - lastLoiterSentMs) >= LOITER_RESEND_INTERVAL_MS)) {
          isLoitering = true;
          Serial.println("[LOITER] 確認人員於進入後持續停留在走廊，無縫發送 LOITER_ALERT！");
          // 連發 3 次（跨度 60ms）確保配合接收端射頻間歇省電視窗 100% 命中送達
          sendAuraPackets(LOITER_ALERT, ALERT_BURST_COUNT);

          nowMs            = getNonZeroMillis();
          lastLoiterSentMs = nowMs;
          currA            = digitalRead(SENSOR_A_PIN);
          currC            = digitalRead(SENSOR_C_PIN);
          prevA            = currA;
          prevC            = currC;
          if (currA == HIGH || currC == HIGH) {
            quietStartMs = nowMs;
          }
        }
      }
    }

    // 防卡死保護：單次事件最長持續監測 60 秒即強制結束監測進入休眠
    if ((nowMs - sessionStartMs) >= MAX_EVENT_MONITOR_MS) {
      Serial.println("[TIMEOUT] 已達單次事件 60 秒最長監測上限，準備進入深度休眠防卡死。");
      break;
    }

    // 外出交錯保護：若 C 先觸發，至少維持清醒監看滿 4 秒才允許休眠判定
    bool outgoingWatchSatisfied = (outgoingWatchMs == 0UL) ||
                                  ((nowMs - outgoingWatchMs) >= OUTGOING_MIN_WATCH_MS);

    // 休眠條件：連續 6 秒 GPIO 2 與 GPIO 3 皆無新觸發且保持 LOW
    if (outgoingWatchSatisfied &&
        currA == LOW && currC == LOW &&
        (nowMs - quietStartMs) >= QUIET_BEFORE_SLEEP_MS) {
      break;
    }

    delay(POLL_INTERVAL_MS);
  }
}

void setup() {
  // 兩顆 AM312 專用軟體 GND，嚴禁接電池負極（先設 OUTPUT LOW 再解除休眠鎖定，避免電位瞬斷）
  pinMode(PIR_GND_PIN, OUTPUT);
  digitalWrite(PIR_GND_PIN, LOW);
  gpio_hold_dis(static_cast<gpio_num_t>(PIR_GND_PIN));

  Serial.begin(115200);
  pinMode(SENSOR_A_PIN, INPUT_PULLDOWN);
  pinMode(SENSOR_C_PIN, INPUT_PULLDOWN);

  bootCount++;
  uint32_t wakeupCauses = esp_sleep_get_wakeup_causes();

  if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_GPIO)) != 0UL) {
    // 外部感測器高電位喚醒：讀取硬體喚醒腳位狀態並進入方向判別與停留偵測狀態機
    uint64_t wakeupPinStatus = esp_sleep_get_gpio_wakeup_status();
    Serial.printf("[WAKE] GPIO 喚醒 (bootCount=%lu, mask=0x%llX)，啟動雙感測器方向與停留判別...\n",
                  static_cast<unsigned long>(bootCount), static_cast<unsigned long long>(wakeupPinStatus));
    runCorridorMonitorLoop(wakeupPinStatus);
  } else if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_TIMER)) != 0UL) {
    // 15 分鐘定時器喚醒：若當下剛好有人觸發感測器則轉入監測，否則連發 3 次心跳後立刻睡回
    if (digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) {
      runCorridorMonitorLoop(0ULL);
    } else {
      Serial.printf("[WAKE] 15 分鐘定時喚醒 (bootCount=%lu)，連發 3 次 HEARTBEAT_PING 報平安。\n",
                    static_cast<unsigned long>(bootCount));
      sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);
    }
  } else {
    // 首次上電或手動 Reset：連發 3 次 HEARTBEAT_PING 測試連線，若感測器為高電位則等待穩定回落
    Serial.printf("[BOOT] 首次上電啟動 (bootCount=%lu)，連發 3 次 HEARTBEAT_PING 建立初始連線。\n",
                  static_cast<unsigned long>(bootCount));
    sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);

    uint32_t settleStart = millis();
    while ((digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) &&
           (millis() - settleStart) < 5000UL) {
      delay(20);
    }
  }

  enterCorridorDeepSleep();
}

void loop() {
  // 系統全程運作於 setup() 並進入 Deep Sleep，不會執行至此
}
