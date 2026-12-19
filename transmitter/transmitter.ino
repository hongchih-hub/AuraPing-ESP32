#include <WiFi.h>         // 引入 Wi-Fi 函式庫，用於啟用與關閉 ESP32 無線射頻介面
#include <esp_now.h>      // 引入 ESP-NOW 點對點無線通訊協定函式庫
#include <esp_wifi.h>     // 引入底層 ESP-IDF Wi-Fi 控制介面（設定固定頻道與關閉射頻）
#include <esp_sleep.h>    // 引入休眠管理函式庫（設定 Light Sleep 與 GPIO／定時器喚醒）
#include <esp_timer.h>    // 引入 64 位元微秒級硬體計時器（休眠期間持續運作不溢位）
#include <driver/gpio.h>  // 引入底層 GPIO 驅動（設定休眠喚醒腳位與清除鎖定狀態）

// ============================================================================
// AuraPing - 走廊偵測端 (Corridor Transmitter - 方案 A 嚴格首觸發方向鎖定版)
// 開發板：ESP32-C3 SuperMini (3 節 AA 電池 4.5V 接 5V 與原生 GND)
// 硬體接線（改裝於左側之 T 字型背靠背雙 AM312）：
//   電池盒正極 -> 5V、負極 -> 原生 GND（嚴禁接至軟體 GND）
//   兩顆 AM312 電源共用：VCC -> 3V3、GND -> GPIO 4（軟體假 GND）
//   外側感測器 A（朝走廊外側，先觸發即鎖定進入並秒閃紅燈）OUT -> GPIO 3
//   內側感測器 C（朝辦公室門口，先觸發即鎖死外出全程靜音）OUT -> GPIO 2
// ============================================================================

constexpr uint8_t SENSOR_A_PIN = 3; // 定義外側感測器 A 訊號腳位為 GPIO 3（朝走廊外側）
constexpr uint8_t SENSOR_C_PIN = 2; // 定義內側感測器 C 訊號腳位為 GPIO 2（朝辦公室門口）
constexpr uint8_t PIR_GND_PIN  = 4; // 定義兩顆 AM312 專用軟體 GND 腳位為 GPIO 4（嚴禁接電池負極）

uint8_t receiverMacAddress[] = {0xC8, 0xDA, 0x29, 0xBF, 0x78, 0xB0}; // 固定綁定辦公桌接收端的真實 MAC 位址

constexpr uint64_t HEARTBEAT_INTERVAL_SEC    = 180ULL;                           // 定時心跳間隔：180 秒（每 3 分鐘報平安一次）
constexpr uint64_t HEARTBEAT_INTERVAL_US     = HEARTBEAT_INTERVAL_SEC * 1000000ULL; // 將心跳間隔換算為微秒供硬體計時器使用
constexpr uint64_t AUTO_REBOOT_INTERVAL_US   = 24ULL * 3600ULL * 1000000ULL;     // 每 24 小時（86400 秒）無人時自動軟重啟一次，清空底層驅動狀態
constexpr uint64_t STUCK_HIGH_COOLDOWN_US    = 5ULL * 1000000ULL;                // 若感測器異常卡在高電位達 60 秒上限，純定時休眠 5 秒防止零毫秒空轉耗電
constexpr uint32_t POST_ENTRY_IGNORE_MS      = 2800UL;                           // 進入後前 2.8 秒視為經過尾波，超過後的新動作才計入滯留判定
constexpr uint32_t LOITER_TRIGGER_DELAY_MS   = 5500UL;                           // 確認進入滿 5.5 秒且有後續動作即切換七彩輪轉（無縫銜接 6 秒紅燈）
constexpr uint32_t LOITER_RESEND_INTERVAL_MS = 3000UL;                           // 滯留期間每 3 秒補發一次彩燈續命封包
constexpr uint32_t MAX_EVENT_MONITOR_MS      = 60000UL;                          // 單次事件最長連續監測上限：60 秒（防止感測器異常卡死耗電）
constexpr uint32_t ENTRY_QUIET_SLEEP_MS      = 4500UL;                           // 進入事件結案靜止時間：4.5 秒皆為 LOW 即休眠（早於接收端 5 秒變綠燈）
constexpr uint32_t EXIT_UNLOCK_QUIET_MS      = 2000UL;                           // 外出事件解鎖靜止時間：2.0 秒皆為 LOW 即解除鎖定，避免漏接後方來客
constexpr uint8_t  ALERT_BURST_COUNT         = 5;                                // 每次事件連發 5 筆封包（總跨度 120ms，確保穿透接收端省電視窗）
constexpr uint32_t BURST_INTERVAL_MS         = 30UL;                             // 連發封包之間的間隔時間：30 毫秒
constexpr uint32_t TX_WAIT_TIMEOUT_MS        = 80UL;                             // 等待單筆 ESP-NOW 發送完成回呼的最長時間：80 毫秒
constexpr uint32_t POLL_INTERVAL_MS          = 5UL;                              // 清醒監測迴圈的感測器取樣週期：5 毫秒（200Hz）
constexpr uint8_t  ESPNOW_CHANNEL            = 1;                                // 固定無線通訊頻道為第 1 頻道（須與接收端完全一致）

enum MessageType : uint8_t { // 定義封包事件類型列舉（佔用 1 位元組）
  MOTION_ALERT   = 1,        // 類型 1：偵測到有人走進辦公室，觸發接收端 6 秒紅燈快閃
  HEARTBEAT_PING = 2,        // 類型 2：每 3 分鐘定時報平安心跳，維持接收端綠燈呼吸
  LOITER_ALERT   = 3         // 類型 3：偵測到人員停留在走廊未離開，觸發接收端七彩輪轉
};

enum EventDirection : uint8_t { // 定義單次喚醒事件的嚴格方向鎖定狀態（方案 A：誰先看到就鎖定）
  DIR_NONE  = 0,                // 尚未鎖定方向（等待首顆感測器觸發）
  DIR_ENTRY = 1,                // 外側 A 先觸發：鎖定為「進入方向」，立刻秒閃紅燈並監測滯留
  DIR_EXIT  = 2                 // 內側 C 先觸發：鎖定為「外出方向」，本次事件全程靜音絕不誤閃紅燈
};

struct __attribute__((packed)) AuraPacket { // 定義緊湊封包結構（不填充對齊位元組，總長固定 5 bytes）
  uint8_t  msgType;                         // 封包事件類型（對應 MessageType）
  uint32_t bootCount;                       // 累計喚醒事件序號（用於除錯與確認新封包）
};

uint32_t bootCount        = 0;        // 累計喚醒次數（Light Sleep 期間保留於記憶體中）
uint64_t lastPacketSentUs = 0ULL;     // 記錄上次送出封包的 64 位元微秒時間戳（防心跳計時被外出動作歸零）
volatile bool txCallbackDone = false; // 標記單筆 ESP-NOW 發送回呼是否已觸發（供中斷與主執行緒共享）

void onDataSent(const esp_now_send_info_t *tx_info, esp_now_send_status_t status) { // ESP-NOW 發送完成回呼函式
  (void)tx_info;       // 略過未使用的傳送資訊指標，避免編譯器警告
  (void)status;        // 略過傳送狀態參數（採 5 連發機制確保可靠送達）
  txCallbackDone = true; // 通知主迴圈本筆封包已發送完成
}

uint32_t getNonZeroMillis() {          // 取得保證不為 0 的毫秒時間戳（避免與未初始化值 0 混淆）
  uint32_t now = millis();             // 讀取系統開機至今的毫秒數
  return (now == 0UL) ? 1UL : now;     // 若剛好為 0（或 49.7 天繞回 0），強制回傳 1
}

void sendAuraPackets(MessageType msgType, uint8_t repeatCount) { // 短暫開啟 Wi-Fi 連發指定次數的封包，送完立刻關閉省電
  WiFi.mode(WIFI_STA);                                           // 切換 Wi-Fi 至工作站（STA）模式以啟動射頻硬體
  WiFi.disconnect(false, true);                                  // 確保不嘗試連線任何路由器，並關閉背景自動重連
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);   // 將無線射頻鎖定至固定的第 1 頻道

  if (esp_now_init() != ESP_OK) {                                // 初始化 ESP-NOW 協定；若底層驅動偶發初始化失敗
    WiFi.mode(WIFI_OFF);                                         // 立即關閉 Wi-Fi 避免空轉耗電
    delay(200);                                                  // 短暫退避 200 毫秒讓射頻電源穩定
    lastPacketSentUs = static_cast<uint64_t>(esp_timer_get_time()); // 推進時間戳防止主迴圈陷入無限快速重試死迴圈
    return;                                                      // 提前結束本次發送流程
  }

  WiFi.setTxPower(WIFI_POWER_19_5dBm);                           // 將發射功率調至最高 19.5 dBm，確保走廊穿牆訊號最強
  esp_now_register_send_cb(onDataSent);                          // 註冊發送完成回呼函式以掌握傳送時序

  esp_now_peer_info_t peerInfo = {};                             // 建立並歸零接收端配對資訊結構體
  memcpy(peerInfo.peer_addr, receiverMacAddress, 6);             // 複製 6 位元組的接收端真實 MAC 位址
  peerInfo.channel = ESPNOW_CHANNEL;                             // 指定通訊頻道為第 1 頻道
  peerInfo.encrypt = false;                                      // 關閉加密以減少喚醒運算時間並保持最低延遲
  if (esp_now_add_peer(&peerInfo) != ESP_OK) {                   // 將接收端加入點對點清單；若偶發失敗
    esp_now_deinit();                                            // 釋放 ESP-NOW 資源
    WiFi.mode(WIFI_OFF);                                         // 關閉 Wi-Fi 射頻省電
    delay(200);                                                  // 短暫退避避免忙等
    lastPacketSentUs = static_cast<uint64_t>(esp_timer_get_time()); // 推進時間戳防止死迴圈耗電
    return;                                                      // 結束本次發送
  }

  AuraPacket pkt;                                                // 宣告即將送出的 5 位元組封包
  pkt.msgType   = static_cast<uint8_t>(msgType);                 // 填入本次事件類型（進入／心跳／滯留）
  pkt.bootCount = bootCount;                                     // 填入目前累計喚醒序號

  for (uint8_t i = 0; i < repeatCount; i++) {                    // 依設定次數（預設 5 次）連發封包
    txCallbackDone = false;                                      // 發送前重設完成旗標
    esp_err_t err  = esp_now_send(receiverMacAddress, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt)); // 送出封包
    if (err == ESP_OK) {                                         // 若封包成功送入底層發送佇列
      uint32_t waitStart = millis();                             // 記錄開始等待回呼的時間點
      while (!txCallbackDone && (millis() - waitStart) < TX_WAIT_TIMEOUT_MS) { // 等待回呼完成或逾時 80ms
        delay(1);                                                // 短暫讓出 CPU 1 毫秒避免看門狗逾時
      }
    }
    if (i + 1 < repeatCount) {                                   // 若後面還有下一筆連發封包
      delay(BURST_INTERVAL_MS);                                  // 間隔 30 毫秒再發，拉開總跨度至 120ms 穿透接收端休眠窗
    }
  }

  esp_now_deinit();                                              // 發送完畢立即反初始化 ESP-NOW 釋放記憶體
  WiFi.mode(WIFI_OFF);                                           // 徹底關閉 Wi-Fi 射頻（由 Arduino 層統一停機避免重複 stop）

  lastPacketSentUs = static_cast<uint64_t>(esp_timer_get_time()); // 更新最後一次實際發封包的 64 位元微秒時間戳
}

void enterCorridorLightSleep(uint64_t sleepDurationUs) {         // 進入 Light Sleep 輕度休眠（GPIO 4 全程維持 LOW 不斷電）
  if (sleepDurationUs < 1000000ULL) {                            // 防呆：若剩餘睡眠時間不足 1 秒
    sleepDurationUs = 1000000ULL;                                // 至少設定為 1 秒，避免過短造成異常立即喚醒
  }

  WiFi.mode(WIFI_OFF);                                           // 休眠前再次確認 Wi-Fi 處於完全關閉狀態
  digitalWrite(PIR_GND_PIN, LOW);                                // 確認 GPIO 4 軟體假 GND 穩定維持 0V 低電位

  bool aStuckHigh = (digitalRead(SENSOR_A_PIN) == HIGH);         // 檢查外側 A 是否異常卡在高電位（例如 60 秒上限跳出時）
  bool cStuckHigh = (digitalRead(SENSOR_C_PIN) == HIGH);         // 檢查內側 C 是否異常卡在高電位

  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);         // 每次睡前先清空所有舊喚醒來源，避免殘留狀態

  if (aStuckHigh || cStuckHigh) {                                // 若任一腳仍卡在 HIGH，不可開高電位喚醒以免 0ms 無限空轉
    uint64_t cooldownUs = (sleepDurationUs < STUCK_HIGH_COOLDOWN_US) ? sleepDurationUs : STUCK_HIGH_COOLDOWN_US; // 取較短冷卻時間
    esp_sleep_enable_timer_wakeup(cooldownUs);                   // 改用純定時器冷卻休眠 5 秒，等感測器自然回落
    Serial.println("[SLEEP] 感測器仍為高電位，改以 5 秒純定時休眠防空轉耗電。"); // 印出防空轉保護訊息
  } else {                                                       // 正常淨空狀態（A 與 C 皆為 LOW）
    gpio_wakeup_enable(static_cast<gpio_num_t>(SENSOR_A_PIN), GPIO_INTR_HIGH_LEVEL); // 啟用外側感測器 A 高電位喚醒
    gpio_wakeup_enable(static_cast<gpio_num_t>(SENSOR_C_PIN), GPIO_INTR_HIGH_LEVEL); // 啟用內側感測器 C 高電位喚醒
    esp_sleep_enable_gpio_wakeup();                              // 開啟 Light Sleep 的 GPIO 喚醒總開關
    esp_sleep_enable_timer_wakeup(sleepDurationUs);              // 設定定時器於剩餘心跳秒數後自動喚醒
    Serial.printf("[SLEEP] 走廊已淨空，進入 Light Sleep（距下次心跳剩餘 %lu 秒）。\n",
                  static_cast<unsigned long>(sleepDurationUs / 1000000ULL)); // 印出休眠除錯資訊
  }

  Serial.flush();                                                // 確保序列埠緩衝輸出完畢再進入休眠
  esp_light_sleep_start();                                       // 正式進入輕度休眠（電流約 0.8mA、喚醒僅需 <1ms）
}

void runCorridorMonitorLoop() {                                  // 方案 A：嚴格首觸發方向鎖定與走廊停留監測狀態機
  uint32_t       sessionStartMs          = getNonZeroMillis();   // 記錄本次監測起點（用於 60 秒防卡死上限）
  uint32_t       quietStartMs            = sessionStartMs;       // 記錄雙感測器開始同時安靜（LOW）的時間點
  EventDirection direction               = DIR_NONE;             // 初始方向為未鎖定（由第一顆觸發的感測器一錘定音）

  int            prevA                   = LOW;                  // 外側感測器 A 前一次取樣電位（初始 LOW 以捕捉首筆變化）
  int            prevC                   = LOW;                  // 內側感測器 C 前一次取樣電位（初始 LOW 以捕捉首筆變化）
  bool           postEntryMotionDetected = false;                // 標記進入 2.8 秒後是否出現新的停留動作（過濾經過尾波）
  bool           isLoitering             = false;                // 標記目前是否已進入七彩滯留補發模式
  bool           newEdgeSinceLastLoiter  = false;                // 標記上次送出彩燈封包後是否又偵測到新動作（完全免疫時間溢位）
  uint32_t       entryConfirmedMs        = 0;                    // 記錄鎖定為進入方向的時間戳
  uint32_t       lastLoiterSentMs        = 0;                    // 記錄上一次發送滯留彩燈封包的時間戳

  while (true) {                                                 // 持續以 200Hz 高頻輪詢直到走廊淨空或逾時
    uint32_t nowMs = getNonZeroMillis();                         // 讀取目前毫秒時間戳
    int      currA = digitalRead(SENSOR_A_PIN);                  // 讀取外側感測器 A 目前電位（HIGH/LOW）
    int      currC = digitalRead(SENSOR_C_PIN);                  // 讀取內側感測器 C 目前電位（HIGH/LOW）

    bool risingA = (prevA == LOW && currA == HIGH);              // 判斷外側感測器 A 是否剛由 LOW 跳變為 HIGH（上升緣）
    bool risingC = (prevC == LOW && currC == HIGH);              // 判斷內側感測器 C 是否剛由 LOW 跳變為 HIGH（上升緣）
    prevA        = currA;                                        // 更新 A 的前態供下一次迴圈比對
    prevC        = currC;                                        // 更新 C 的前態供下一次迴圈比對

    if (risingA) {                                               // 若外側 A 出現上升緣
      Serial.printf("[EDGE] 外側 A (GPIO %u) 觸發 @ %lu ms\n", SENSOR_A_PIN, static_cast<unsigned long>(nowMs)); // 印出除錯紀錄
    }
    if (risingC) {                                               // 若內側 C 出現上升緣
      Serial.printf("[EDGE] 內側 C (GPIO %u) 觸發 @ %lu ms\n", SENSOR_C_PIN, static_cast<unsigned long>(nowMs)); // 印出除錯紀錄
    }

    // ------------------------------------------------------------------------
    // 核心規則（方案 A：誰先看到就嚴格鎖定方向，本次事件結案前絕不反悔）
    // ------------------------------------------------------------------------
    if (direction == DIR_NONE) {                                 // 僅在尚未鎖定方向時判斷第一顆觸發的是誰
      if (currA == HIGH && currC == LOW) {                       // 情況 1：外側 A 率先觸發（且內側 C 仍為靜止）
        direction               = DIR_ENTRY;                     // 嚴格鎖定本次事件為「進入方向」
        postEntryMotionDetected = false;                         // 重設尾波後新動作旗標
        newEdgeSinceLastLoiter  = false;                         // 重設彩燈續命動作旗標
        Serial.printf("[ENTRY] 方案 A：外側 A (GPIO %u) 率先觸發！0 延遲連發 %u 次 MOTION_ALERT\n",
                      SENSOR_A_PIN, ALERT_BURST_COUNT);          // 印出進入警報紀錄
        sendAuraPackets(MOTION_ALERT, ALERT_BURST_COUNT);        // 立即連發 5 次進入警報讓接收端秒閃 6 秒紅燈

        entryConfirmedMs = getNonZeroMillis();                   // 記錄發送完成時間作為滯留計時起點
        sessionStartMs   = entryConfirmedMs;                     // 重設 60 秒防卡死上限起算點
        nowMs            = entryConfirmedMs;                     // 同步目前時間戳（發送封包耗時約 150ms）
        currA            = digitalRead(SENSOR_A_PIN);            // 重新讀取發送完當下的外側電位
        currC            = digitalRead(SENSOR_C_PIN);            // 重新讀取發送完當下的內側電位
        prevA            = currA;                                // 同步更新前態避免誤抓上升緣
        prevC            = currC;                                // 同步更新前態避免誤抓上升緣
        quietStartMs     = nowMs;                                // 重設靜止計時起點
      } else if (currC == HIGH && currA == LOW) {                // 情況 2：內側 C 率先觸發（人員從辦公室走出去）
        direction = DIR_EXIT;                                    // 嚴格鎖死為「外出方向」：後續就算碰到 A 或 C 再晃動也絕不發紅燈
        Serial.printf("[EXIT] 方案 A：內側 C (GPIO %u) 率先觸發！鎖死為外出靜音模式直到走廊淨空。\n",
                      SENSOR_C_PIN);                             // 印出外出鎖定紀錄
      } else if (currA == HIGH && currC == HIGH) {               // 情況 3：喚醒瞬間雙腳同時高電位（無法分辨先後或環境雜訊）
        direction = DIR_EXIT;                                    // 保守鎖定為靜音忽略，杜絕雙腳同時高電位造成誤閃紅燈
        Serial.println("[IGNORE] 喚醒瞬間雙感測器同時高電位，保守靜音等待走廊淨空重置。"); // 印出保護紀錄
      }
    }

    if (currA == HIGH || currC == HIGH || risingA || risingC) {  // 只要任一顆感測器仍為 HIGH 或剛有新動作
      quietStartMs = nowMs;                                      // 重設「連續靜止結案」計時器
    }

    if (direction == DIR_ENTRY) {                                // 僅在已鎖定為「進入方向」時才追蹤走廊滯留（外出絕不觸發彩燈）
      if ((nowMs - entryConfirmedMs) >= POST_ENTRY_IGNORE_MS) {  // 進入超過 2.8 秒（避開正常走過之尾波）後
        if (risingA || risingC) {                                // 若任一顆感測器出現新的上升緣動作
          postEntryMotionDetected = true;                        // 確認人員確實停留在走廊未離開
          newEdgeSinceLastLoiter  = true;                        // 標記有新動作可供彩燈續命
        }
      }

      if ((nowMs - entryConfirmedMs) >= LOITER_TRIGGER_DELAY_MS) { // 進入滿 5.5 秒（無縫銜接 6 秒紅燈）
        bool stillPresent = false;                               // 初始化目前是否仍在現場旗標
        if (!isLoitering) {                                      // 首次判斷是否切入七彩滯留模式
          stillPresent = postEntryMotionDetected || (currA == HIGH) || (currC == HIGH); // 須有尾波後新動作或仍持續為 HIGH
        } else {                                                 // 若已在七彩滯留模式中
          stillPresent = (currA == HIGH) || (currC == HIGH) || newEdgeSinceLastLoiter;  // 持續有高電位或新動作即續命
        }

        if (stillPresent && (!isLoitering || (nowMs - lastLoiterSentMs) >= LOITER_RESEND_INTERVAL_MS)) { // 首次進入或距上次補發滿 3 秒
          isLoitering            = true;                         // 標記進入七彩滯留模式
          newEdgeSinceLastLoiter = false;                        // 消耗本次動作續命旗標，等待下一波新動作
          Serial.println("[LOITER] 確認人員於進入後持續停留在走廊，無縫發送 LOITER_ALERT！"); // 印出滯留警示紀錄
          sendAuraPackets(LOITER_ALERT, ALERT_BURST_COUNT);      // 連發 5 次滯留封包讓接收端持續七彩輪轉

          nowMs            = getNonZeroMillis();                 // 更新發送完後的目前時間
          lastLoiterSentMs = nowMs;                              // 記錄本次滯留封包發送時間點
          currA            = digitalRead(SENSOR_A_PIN);          // 重新讀取外側感測器電位
          currC            = digitalRead(SENSOR_C_PIN);          // 重新讀取內側感測器電位
          prevA            = currA;                              // 同步更新外側前態
          prevC            = currC;                              // 同步更新內側前態
          if (currA == HIGH || currC == HIGH) {                  // 若當下仍偵測到高電位
            quietStartMs = nowMs;                                // 重設靜止計時起點
          }
        }
      }
    }

    if ((nowMs - sessionStartMs) >= MAX_EVENT_MONITOR_MS) {      // 若單次監測已達 60 秒最長上限
      Serial.println("[TIMEOUT] 已達單次事件 60 秒最長監測上限，強制結束並準備休眠。"); // 印出防卡死超時訊息
      break;                                                     // 強制跳出監測迴圈準備休眠
    }

    uint32_t quietTargetMs = (direction == DIR_ENTRY) ? ENTRY_QUIET_SLEEP_MS : EXIT_UNLOCK_QUIET_MS; // 進入需靜止 4.5 秒、外出僅需 2 秒快速解鎖
    if (currA == LOW && currC == LOW &&                          // 雙感測器目前皆已回落低電位
        (nowMs - quietStartMs) >= quietTargetMs) {               // 且已連續安靜滿指定結案秒數
      break;                                                     // 徹底結案跳出迴圈，返回 loop() 進入休眠
    }

    delay(POLL_INTERVAL_MS);                                     // 間隔 5 毫秒進行下一次感測器取樣
  }
}

void setup() {                                                   // 系統開機初始化流程（僅在通電或每 24 小時自癒重啟時執行）
  setCpuFrequencyMhz(80);                                        // 將 CPU 降頻至 80MHz，兼顧 Wi-Fi 穩定與最低功耗零發熱

  gpio_deep_sleep_hold_dis();                                    // 清除舊版韌體可能殘留的 Deep Sleep 全域腳位鎖定
  gpio_hold_dis(static_cast<gpio_num_t>(PIR_GND_PIN));           // 解除 GPIO 4 單腳鎖定
  pinMode(PIR_GND_PIN, OUTPUT);                                  // 將 GPIO 4 設為輸出模式，作為兩顆 AM312 專用軟體 GND
  digitalWrite(PIR_GND_PIN, LOW);                                // 輸出 0V 低電位供電給兩顆 AM312（嚴禁接電池負極）

  Serial.begin(115200);                                          // 啟動 USB CDC 序列埠供除錯監看（鮑率 115200）
  pinMode(SENSOR_A_PIN, INPUT_PULLDOWN);                         // 設定外側感測器 A 為帶下拉電阻之輸入腳，防浮接雜訊
  pinMode(SENSOR_C_PIN, INPUT_PULLDOWN);                         // 設定內側感測器 C 為帶下拉電阻之輸入腳，防浮接雜訊

  bootCount = 1;                                                 // 初始化喚醒序號為 1
  Serial.printf("[BOOT] 方案 A 啟動 (bootCount=%lu)，連發 %u 次 HEARTBEAT_PING 建立初始連線。\n",
                static_cast<unsigned long>(bootCount), ALERT_BURST_COUNT); // 印出開機啟動訊息
  sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);            // 開機立刻連發 5 次心跳，讓接收端馬上轉為綠燈呼吸

  uint32_t settleStart = millis();                               // 記錄開機暖機等待起點
  while ((digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) && // 若任一感測器剛上電處於高電位
         (millis() - settleStart) < 5000UL) {                    // 最多等待 5 秒讓 AM312 暖機穩定回落 LOW
    delay(20);                                                   // 每 20 毫秒檢查一次
  }
}

void loop() {                                                    // 主迴圈：負責定時心跳補發、24 小時自癒重啟與休眠喚醒調度
  uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());  // 讀取 64 位元開機累積微秒數（休眠期間持續累加）

  if (nowUs >= AUTO_REBOOT_INTERVAL_US &&                        // 若已連續不間斷運行滿 24 小時
      digitalRead(SENSOR_A_PIN) == LOW &&                        // 且確認目前外側無人
      digitalRead(SENSOR_C_PIN) == LOW) {                        // 且確認目前內側無人
    Serial.println("[HEALTH] 連續運行滿 24 小時且走廊淨空，執行自癒軟重啟以清空底層驅動狀態..."); // 印出自癒重啟紀錄
    Serial.flush();                                              // 輸出完整訊息
    ESP.restart();                                               // 執行軟重啟，徹底重置 Wi-Fi／ESP-NOW 狀態並發送新心跳
  }

  uint64_t elapsedUs = (nowUs >= lastPacketSentUs) ? (nowUs - lastPacketSentUs) : HEARTBEAT_INTERVAL_US; // 計算距上次發封包經過時間
  if (elapsedUs >= HEARTBEAT_INTERVAL_US) {                      // 若距上次實際發送封包已滿 3 分鐘（例如期間都在處理外出）
    bootCount++;                                                 // 累加事件序號
    Serial.printf("[HEARTBEAT] 距上次發送封包已滿 3 分鐘 (bootCount=%lu)，睡前強制補發 HEARTBEAT_PING。\n",
                  static_cast<unsigned long>(bootCount));        // 印出強制補發心跳紀錄
    sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);          // 強制連發 5 次心跳，絕不讓接收端誤判失聯亮黃燈
    elapsedUs = 0ULL;                                            // 重設經過時間為 0
  }

  enterCorridorLightSleep(HEARTBEAT_INTERVAL_US - elapsedUs);    // 進入 Light Sleep，只睡距離下次 3 分鐘心跳的剩餘時間

  bootCount++;                                                   // 喚醒後累加事件序號
  uint32_t wakeupCauses = esp_sleep_get_wakeup_causes();         // 讀取硬體喚醒原因位元遮罩（GPIO 或定時器）

  if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_GPIO)) != 0UL) {  // 若由任一顆 AM312 感測器高電位喚醒
    Serial.printf("[WAKE] Light Sleep GPIO 喚醒 (bootCount=%lu)，進入方案 A 嚴格方向鎖定監測...\n",
                  static_cast<unsigned long>(bootCount));        // 印出 GPIO 喚醒訊息
    runCorridorMonitorLoop();                                    // 進入方案 A 方向鎖定與停留監測狀態機
  } else if ((wakeupCauses & (1UL << ESP_SLEEP_WAKEUP_TIMER)) != 0UL) { // 若由定時器喚醒
    if (digitalRead(SENSOR_A_PIN) == HIGH || digitalRead(SENSOR_C_PIN) == HIGH) { // 若剛好當下有感測器被觸發
      runCorridorMonitorLoop();                                  // 優先轉入動態方向監測
    } else {                                                     // 若走廊無人
      Serial.printf("[WAKE] 3 分鐘定時喚醒 (bootCount=%lu)，連發 %u 次 HEARTBEAT_PING 報平安。\n",
                    static_cast<unsigned long>(bootCount), ALERT_BURST_COUNT); // 印出定時心跳訊息
      sendAuraPackets(HEARTBEAT_PING, ALERT_BURST_COUNT);        // 連發 5 次報平安心跳封包
    }
  }
}
