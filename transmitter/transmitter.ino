#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <driver/gpio.h>

// ============================================================================
// AuraPing - 走廊偵測端 (Corridor Transmitter - Light Sleep 不斷電低耗能版)
// 開發板：ESP32-C3 SuperMini (3 節 AA 電池 4.5V 接 5V 與 GND，FQBN: esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio)
// 硬體接線（T 字型背靠背雙 AM312 方向判別，中間有不透光隔板，請勿更動腳位）：
//   電池盒電源：正極 -> 5V、負極 -> 原生 GND（嚴禁接至軟體 GND）
//   兩顆 AM312 電源共用：VCC -> 3V3、GND -> GPIO 4（軟體專用假 GND，Light Sleep 全程維持 LOW 不斷電）
//   外側感測器 A (朝走廊外側，抓來客，改裝於左側對調)     OUT -> GPIO 3
//   內側感測器 C (朝辦公室門口，抓離開停留，改裝於左側對調) OUT -> GPIO 2
// ============================================================================

// 硬體腳位定義（僅對調左右感測器腳位，所有偵測與休眠邏輯完全不變）
constexpr uint8_t SENSOR_A_PIN = 3; // 外側感測器 A（朝走廊外側，原 GPIO 2 對調為 GPIO 3）
constexpr uint8_t SENSOR_C_PIN = 2; // 內側感測器 C（朝辦公室門口，原 GPIO 3 對調為 GPIO 2）
constexpr uint8_t PIR_GND_PIN  = 4; // 兩顆 AM312 專用軟體 GND，嚴禁接電池負極

// 接收端真實 MAC Address（由本機自動燒錄流程讀取接收端後自動寫入）
uint8_t receiverMacAddress[] = {0xC8, 0xDA, 0x29, 0xBF, 0x78, 0xB0};

// 輕度休眠與時間判別參數定義
constexpr uint64_t HEARTBEAT_INTERVAL_SEC    = 180ULL;                     // 3 分鐘 (180 秒) 快心跳，接收端上電最多 3 分鐘自動連線變綠燈
constexpr uint64_t HEARTBEAT_INTERVAL_US     = HEARTBEAT_INTERVAL_SEC * 1000000ULL;
constexpr uint32_t ENTRY_WINDOW_MAX_MS       = 2800UL;                     // A -> C 進入判定最大時間差：2800 ms（消除走回來誤配舊訊號）
constexpr uint32_t OUTGOING_MIN_WATCH_MS     = 3500UL;                     // C 先觸發（外出）至少維持清醒監看：3.5 秒
constexpr uint32_t POST_ENTRY_IGNORE_MS      = 2800UL;                     // 進入後前 2.8 秒視為原本經過尾波，其後新動作即列入停留判定
constexpr uint32_t LOITER_TRIGGER_DELAY_MS   = 5500UL;                     // 進入滿 5.5 秒（提前無縫銜接 6 秒紅燈）若仍有新動作即切彩燈
constexpr uint32_t LOITER_RESEND_INTERVAL_MS = 3000UL;                     // 停留期間每隔 3 秒補發一次 LOITER_ALERT
constexpr uint32_t MAX_EVENT_MONITOR_MS      = 60000UL;                    // 單次事件最長持續監測上限：60 秒（防卡死）
constexpr uint32_t QUIET_BEFORE_SLEEP_MS     = 4500UL;                     // 連續 4.5 秒雙腳皆 LOW 即結案休眠（比接收端 5 秒變綠燈早 0.5 秒）
constexpr uint8_t  ALERT_BURST_COUNT         = 5;                          // 每次事件連發 5 次（跨度 120ms，100% 穿透接收端 100ms 省電週期）
constexpr uint32_t BURST_INTERVAL_MS         = 30UL;                       // 連發間隔：30 ms
constexpr uint32_t TX_WAIT_TIMEOUT_MS        = 80UL;                       // 單筆 ESP-NOW 發送回呼等待上限
constexpr uint32_t POLL_INTERVAL_MS          = 5UL;                        // 邊緣偵測取樣間隔

// ESP-NOW 固定頻道（須與 receiver.ino 一致）
constexpr uint8_t ESPNOW_CHANNEL = 1;

// 通訊封包定義（須與 receiver.ino 完全一致：5 bytes）
enum MessageType : uint8_t {
  MOTION_ALERT   = 1, // 有人走進辦公室，觸發急促紅燈 (6 秒)
  HEARTBEAT_PING = 2, // 15 分鐘定時報平安心跳
  LOITER_ALERT   = 3  // 人員停留在走廊不走，觸發七彩輪轉循環
};

struct __attribute__((packed)) AuraPacket {
  uint8_t  msgType;
  uint32_t bootCount;
};

// 累計喚醒事件次數與上次真正發送封包時間戳（Light Sleep 期間 RAM 與 esp_timer 皆持續保留）
uint32_t bootCount        = 0;
uint64_t lastPacketSentUs = 0ULL;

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

// 短暫開啟射頻發送指定次數之 AuraPacket，發送後立即關閉 Wi-Fi 節省電池電力與防止發熱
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

  // 記錄上次真正送出封包的底層時間戳，避免外出或單側觸發把 3 分鐘心跳倒數歸零
  lastPacketSentUs = static_cast<uint64_t>(esp_timer_get_time());
}

// 進入 Light Sleep 輕度休眠（僅睡剩餘心跳秒數，絕不因外出動作歸零 3 分鐘心跳）
void enterCorridorLightSleep(uint64_t sleepDurationUs) {
  if (sleepDurationUs < 1000000ULL) {
    sleepDurationUs = 1000000ULL;
  }

  // 確保 Wi-Fi 已關閉，且 GPIO 4 穩定輸出 LOW
  WiFi.mode(WIFI_OFF);
  digitalWrite(PIR_GND_PIN, LOW);

  // 啟用雙感測器高電位輕度休眠喚醒 + 剩餘時間定時心跳喚醒
  gpio_wakeup_enable(static_cast<gpio_num_t>(SENSOR_A_PIN), GPIO_INTR_HIGH_LEVEL);
  gpio_wakeup_enable(static_cast<gpio_num_t>(SENSOR_C_PIN), GPIO_INTR_HIGH_LEVEL);
  esp_sleep_enable_gpio_wakeup();
  esp_sleep_enable_timer_wakeup(sleepDurationUs);

  Serial.printf("[SLEEP] 走廊已淨空，進入 Light Sleep（距下次心跳剩餘 %lu 秒）。\n",
                static_cast<unsigned long>(sleepDurationUs / 1000000ULL));
  Serial.flush();

  esp_light_sleep_start();
}

// GPIO 喚醒後執行之高頻進出方向判別與停留偵測狀態機（喚醒延遲 <1ms，精準捕捉 A -> C 順序）
void runCorridorMonitorLoop() {
  uint32_t sessionStartMs   = getNonZeroMillis();
  uint32_t quietStartMs     = sessionStartMs;
  uint32_t outgoingWatchMs  = 0;

  // 以 LOW 作為初始前態，確保喚醒當下已處於 HIGH 的感測器能被立即捕捉為第一個上升緣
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
      Serial.printf("[EDGE] 外側感測器 A (GPIO %u) 上升緣 @ %lu ms\n", SENSOR_A_PIN, static_cast<unsigned long>(t_A));
    }

    if (risingC) {
      t_C              = nowMs;
      lastRisingEdgeMs = nowMs;
      Serial.printf("[EDGE] 內側感測器 C (GPIO %u) 上升緣 @ %lu ms\n", SENSOR_C_PIN, static_cast<unsigned long>(t_C));

      // 進入事件判定：外側 A 先觸發，5 秒內內側 C 再觸發（Light Sleep 喚醒 <1ms，並允許同時刻雙高補抓）
      if (!isLoitering && t_A != 0UL && t_C >= t_A && (t_C - t_A) <= ENTRY_WINDOW_MAX_MS) {
        uint32_t dt = t_C - t_A;
        Serial.printf("[ENTRY] 偵測到進入方向 A -> C (dt=%lu ms)！連發 3 次 MOTION_ALERT\n",
                      static_cast<unsigned long>(dt));
        sendAuraPackets(MOTION_ALERT, ALERT_BURST_COUNT);

        // 重設 t_A = 0 並啟動停留監測計時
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
          stillPresent = postEntryMotionDetected || (currA == HIGH) || (currC == HIGH);
        } else {
          stillPresent = (currA == HIGH) || (currC == HIGH) || (lastRisingEdgeMs > lastLoiterSentMs);
        }
        if (stillPresent && (!isLoitering || (nowMs - lastLoiterSentMs) >= LOITER_RESEND_INTERVAL_MS)) {
          isLoitering = true;
          Serial.println("[LOITER] 確認人員於進入後持續停留在走廊，無縫發送 LOITER_ALERT！");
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
      Serial.println("[TIMEOUT] 已達單次事件 60 秒最長監測上限，強制結束並準備休眠。");
      break;
    }

    // 外出交錯保護：若 C 先觸發，至少維持清醒監看滿 3.5 秒才允許休眠判定
    bool outgoingWatchSatisfied = (outgoingWatchMs == 0UL) ||
                                  ((nowMs - outgoingWatchMs) >= OUTGOING_MIN_WATCH_MS);

    // 休眠條件：連續 4.5 秒雙腳皆 LOW 無新觸發（比接收端 5 秒變回綠燈早 0.5 秒結案）
    if (outgoingWatchSatisfied &&
        currA == LOW && currC == LOW &&
        (nowMs - quietStartMs) >= QUIET_BEFORE_SLEEP_MS) {
      break;
    }

    delay(POLL_INTERVAL_MS);
  }
}

void setup() {
  // 降頻至 80MHz 降低清醒監看期間功耗與發熱
  setCpuFrequencyMhz(80);

  // 清除先前韌體可能殘留的 Deep Sleep 腳位鎖定，並將 GPIO 4 穩固設為 AM312 專用軟體 GND
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis(static_cast<gpio_num_t>(PIR_GND_PIN));
  pinMode(PIR_GND_PIN, OUTPUT);
  digitalWrite(PIR_GND_PIN, LOW);

  Serial.begin(115200);
  pinMode(SENSOR_A_PIN, INPUT_PULLDOWN);
  pinMode(SENSOR_C_PIN, INPUT_PULLDOWN);

  // 首次上電：發送 3 次 HEARTBEAT_PING 建立初始連線，讓接收端立刻轉為綠燈呼吸
  bootCount = 1;
  Serial.printf("[BOOT] 首次上電啟動 (bootCount=%lu)，連發 3 次 HEARTBEAT_PING 建立初始連線。\n",
                static_cast<unsigned long>(bootCount));
  sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);

  // 等待兩顆 AM312 開機暖機穩定並回落 LOW（最多等 5 秒），再進入第一次 Light Sleep
  uint32_t settleStart = millis();
  while ((digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) &&
         (millis() - settleStart) < 5000UL) {
    delay(20);
  }
}

void loop() {
  // 計算距離上次真正送出封包經過的時間；若已滿 3 分鐘（例如期間多為外出或單側觸發），睡前強制補發心跳
  uint64_t nowUs     = static_cast<uint64_t>(esp_timer_get_time());
  uint64_t elapsedUs = (nowUs >= lastPacketSentUs) ? (nowUs - lastPacketSentUs) : HEARTBEAT_INTERVAL_US;
  if (elapsedUs >= HEARTBEAT_INTERVAL_US) {
    bootCount++;
    Serial.printf("[HEARTBEAT] 距上次發送封包已滿 3 分鐘 (bootCount=%lu)，睡前強制補發 HEARTBEAT_PING。\n",
                  static_cast<unsigned long>(bootCount));
    sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);
    elapsedUs = 0ULL;
  }

  // 進入 Light Sleep，只睡距離下次 3 分鐘心跳的剩餘時間
  enterCorridorLightSleep(HEARTBEAT_INTERVAL_US - elapsedUs);

  // 喚醒後（<1ms）立刻判斷喚醒來源
  bootCount++;
  uint32_t wakeupCauses = esp_sleep_get_wakeup_causes();

  if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_GPIO)) != 0UL) {
    Serial.printf("[WAKE] Light Sleep GPIO 喚醒 (bootCount=%lu)，啟動雙感測器方向與停留判別...\n",
                  static_cast<unsigned long>(bootCount));
    runCorridorMonitorLoop();
  } else if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_TIMER)) != 0UL) {
    if (digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) {
      runCorridorMonitorLoop();
    } else {
      Serial.printf("[WAKE] 3 分鐘定時喚醒 (bootCount=%lu)，連發 5 次 HEARTBEAT_PING 報平安。\n",
                    static_cast<unsigned long>(bootCount));
      sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);
    }
  }
}
