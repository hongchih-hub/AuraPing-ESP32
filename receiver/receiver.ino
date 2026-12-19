#include <WiFi.h>     // 引入 Wi-Fi 函式庫，用於初始化 ESP32-C3 無線射頻介面
#include <esp_now.h>  // 引入 ESP-NOW 點對點無線通訊協定函式庫
#include <esp_wifi.h> // 引入底層 ESP-IDF Wi-Fi 控制介面（設定頻道、間歇休眠省電與功率）
#include <math.h>     // 引入數學函式庫（供呼吸燈餘弦波、伽瑪校正與色相計算使用）

// ============================================================================
// AuraPing - 辦公桌接收端 (Desk Receiver - 雙 PIR 四態 + 四腳 RGB 逐行註解版)
// 開發板：ESP32-C3 SuperMini (5V Type-C 插電供電，FQBN: esp32:esp32:esp32c3:CDCOnBoot=cdc,FlashMode=dio)
// 硬體接線（四腳共陰極 RGB LED 模組 GND / R / G / B）：
//   共同腳 (GND / -) -> GND
//   紅光腳 (R)       -> GPIO 5（若模組板載無電阻請串聯 220Ω）
//   綠光腳 (G)       -> GPIO 4（若模組板載無電阻請串聯 220Ω）
//   藍光腳 (B)       -> GPIO 6（若模組板載無電阻請串聯 220Ω）
// ============================================================================

constexpr uint8_t LED_RED_PIN   = 5; // 定義 RGB 紅光腳位為 GPIO 5
constexpr uint8_t LED_GREEN_PIN = 4; // 定義 RGB 綠光腳位為 GPIO 4
constexpr uint8_t LED_BLUE_PIN  = 6; // 定義 RGB 藍光腳位為 GPIO 6

constexpr uint32_t PWM_FREQ_HZ  = 5000; // 設定 LED PWM 調光頻率為 5000 Hz（肉眼無閃爍）
constexpr uint8_t  PWM_RES_BITS = 8;    // 設定 PWM 解析度為 8 位元（亮度範圍 0 ~ 255）

constexpr uint32_t MOTION_ALERT_DURATION_MS = 6UL * 1000UL;         // 有人走進辦公室：急促鮮紅快閃持續 6 秒
constexpr uint32_t LOITER_HOLD_DURATION_MS  = 5UL * 1000UL;         // 走廊停留警示：每次收到封包維持七彩輪轉 5 秒
constexpr uint32_t OFFLINE_TIMEOUT_MS       = 12UL * 60UL * 1000UL; // 失聯／沒電警示門檻：連續 12 分鐘未收到封包亮黃燈

constexpr uint32_t STANDBY_BREATH_CYCLE_MS  = 2600UL; // 正常待機鮮明翠綠呼吸週期：2.6 秒
constexpr uint32_t MOTION_FLASH_PERIOD_MS   = 250UL;  // 有人進入急促鮮紅快閃週期：0.25 秒（4Hz 高頻閃爍）
constexpr uint32_t LOITER_RAINBOW_CYCLE_MS  = 1800UL; // 走廊停留 360° 七彩霓虹輪轉週期：1.8 秒一圈

constexpr uint8_t OFFLINE_AMBER_RED_DUTY   = 255; // 失聯暖琥珀黃燈之紅光 PWM 亮度（全開）
constexpr uint8_t OFFLINE_AMBER_GREEN_DUTY = 110; // 失聯暖琥珀黃燈之綠光 PWM 亮度（校正比例呈純正暖橘黃）
constexpr uint8_t OFFLINE_AMBER_BLUE_DUTY  = 0;   // 失聯暖琥珀黃燈之藍光 PWM 亮度（關閉）

constexpr uint8_t ESPNOW_CHANNEL = 1; // 固定無線通訊頻道為第 1 頻道（須與偵測端一致）

enum MessageType : uint8_t { // 定義 ESP-NOW 封包類型列舉（須與 transmitter.ino 完全一致）
  MOTION_ALERT   = 1,        // 類型 1：有人走進辦公室，觸發 6 秒急促鮮紅快閃
  HEARTBEAT_PING = 2,        // 類型 2：每 3 分鐘定時報平安心跳，維持綠燈呼吸
  LOITER_ALERT   = 3         // 類型 3：有人停留在走廊不走，觸發 360° 七彩霓虹輪轉
};

struct __attribute__((packed)) AuraPacket { // 定義緊湊無線封包結構（總長固定 5 bytes）
  uint8_t  msgType;                         // 封包事件類型（對應 MessageType）
  uint32_t bootCount;                       // 偵測端累計喚醒序號
};

enum LedState : uint8_t {   // 定義四種非阻塞式 RGB 燈效狀態
  STATE_STANDBY_GREEN = 0,  // 狀態 0：鮮明翠綠呼吸（正常待機）
  STATE_MOTION_RED    = 1,  // 狀態 1：滿亮度急促鮮紅快閃（有人進入，6 秒）
  STATE_LOITER_CYCLE  = 2,  // 狀態 2：360° 全彩七彩輪轉（走廊停留，每次 5 秒）
  STATE_OFFLINE_AMBER = 3   // 狀態 3：暖琥珀橘黃恆亮（開機等待連線／超過 12 分鐘失聯）
};

constexpr uint8_t   RX_QUEUE_SIZE = 8;                           // 定義封包環狀佇列容量為 8 筆（避免連發遺漏）
portMUX_TYPE        rxMux         = portMUX_INITIALIZER_UNLOCKED; // 宣告跨任務自旋鎖，確保 Wi-Fi 回呼與主迴圈讀寫安全
volatile AuraPacket rxQueue[RX_QUEUE_SIZE];                      // 宣告存放已接收封包的環狀緩衝陣列
volatile uint8_t    rxHead        = 0;                           // 環狀佇列寫入索引（由接收回呼遞增）
volatile uint8_t    rxTail        = 0;                           // 環狀佇列讀取索引（由主迴圈遞增）

LedState currentState        = STATE_OFFLINE_AMBER; // 目前燈效狀態（開機預設暖黃燈恆亮，收到首筆封包轉綠燈）
uint32_t lastValidPacketMs   = 0;                   // 記錄最後一次收到合法封包的毫秒時間戳
uint32_t motionAlertStartMs  = 0;                   // 記錄本次 6 秒紅燈警報開始的毫秒時間戳
uint32_t loiterAnimStartMs   = 0;                   // 記錄本次七彩輪轉動畫起點的毫秒時間戳
uint32_t loiterLastRefreshMs = 0;                   // 記錄最後一次收到停留續命封包的毫秒時間戳
uint32_t lastMotionLogMs     = 0;                   // 節流紀錄：避免 5 連發進入封包在序列埠重複洗版
uint32_t lastLoiterLogMs     = 0;                   // 節流紀錄：避免 5 連發停留封包在序列埠重複洗版
uint32_t lastHeartbeatLogMs  = 0;                   // 節流紀錄：避免 5 連發心跳封包在序列埠重複洗版
uint32_t lastMacPrintMs      = 0;                   // 記錄上次開機自動印出 MAC 的時間戳
uint8_t  macPrintCount       = 0;                   // 記錄開機已補印 MAC 的次數（最多 15 次）
int16_t  lastRedDuty         = -1;                  // 快取上次紅光 PWM 值（未變動不重寫暫存器以省電）
int16_t  lastGreenDuty       = -1;                  // 快取上次綠光 PWM 值
int16_t  lastBlueDuty        = -1;                  // 快取上次藍光 PWM 值

String receiverMacStr = ""; // 儲存開機讀取到的接收端 MAC 位址字串（僅初始化寫一次，無記憶體洩漏）

void onDataRecv(const esp_now_recv_info_t *esp_now_info, const uint8_t *data, int data_len) { // ESP-NOW 收到封包回呼函式
  (void)esp_now_info;                                  // 略過未使用的來源資訊指標
  if (data == nullptr || data_len != sizeof(AuraPacket)) { // 檢查指標有效且長度必須嚴格等於 5 位元組
    return;                                            // 非合法封包長度直接丟棄
  }

  AuraPacket pkt;                                      // 宣告區域暫存封包結構
  memcpy(&pkt, data, sizeof(AuraPacket));              // 安全複製原始位元組至封包結構
  if (pkt.msgType != MOTION_ALERT &&                   // 檢查封包類型是否為合法的 3 種定義之一
      pkt.msgType != HEARTBEAT_PING &&
      pkt.msgType != LOITER_ALERT) {
    return;                                            // 未知類型直接忽略
  }

  portENTER_CRITICAL(&rxMux);                          // 進入臨界區鎖定佇列，防止主迴圈同時讀寫衝突
  uint8_t nextHead = static_cast<uint8_t>((rxHead + 1U) % RX_QUEUE_SIZE); // 計算下一個環狀寫入位置
  if (nextHead != rxTail) {                            // 若佇列尚未滿載
    rxQueue[rxHead].msgType   = pkt.msgType;           // 寫入封包類型
    rxQueue[rxHead].bootCount = pkt.bootCount;         // 寫入封包序號
    rxHead                    = nextHead;              // 推進寫入索引
  }
  portEXIT_CRITICAL(&rxMux);                           // 離開臨界區釋放鎖
}

void setRgbPwm(uint8_t redDuty, uint8_t greenDuty, uint8_t blueDuty) { // 寫入共陰極 RGB 三通道 PWM 佔空比
  if (static_cast<int16_t>(redDuty) != lastRedDuty) {  // 僅在紅光數值實際改變時更新硬體暫存器
    ledcWrite(LED_RED_PIN, redDuty);                   // 輸出紅光 PWM
    lastRedDuty = static_cast<int16_t>(redDuty);       // 更新紅光快取
  }
  if (static_cast<int16_t>(greenDuty) != lastGreenDuty) { // 僅在綠光數值實際改變時更新硬體暫存器
    ledcWrite(LED_GREEN_PIN, greenDuty);               // 輸出綠光 PWM
    lastGreenDuty = static_cast<int16_t>(greenDuty);   // 更新綠光快取
  }
  if (static_cast<int16_t>(blueDuty) != lastBlueDuty) { // 僅在藍光數值實際改變時更新硬體暫存器
    ledcWrite(LED_BLUE_PIN, blueDuty);                 // 輸出藍光 PWM
    lastBlueDuty = static_cast<int16_t>(blueDuty);     // 更新藍光快取
  }
}

uint8_t computeBreathDuty(uint32_t nowMs, uint32_t cycleMs, uint8_t minDuty, uint8_t maxDuty) { // 計算伽瑪校正平滑呼吸亮度
  float phase = static_cast<float>(nowMs % cycleMs) / static_cast<float>(cycleMs); // 計算目前位於呼吸週期的比例 (0.0 ~ 1.0)
  float wave  = 0.5f * (1.0f - cosf(2.0f * static_cast<float>(M_PI) * phase));     // 以餘弦波產生平滑的 0 -> 1 -> 0 起伏
  float gamma = powf(wave, 1.8f);                      // 套用伽瑪曲線，讓視覺亮暗變化更自然柔和
  float val   = static_cast<float>(minDuty) + gamma * static_cast<float>(maxDuty - minDuty); // 映射至目標亮度區間
  if (val < 0.0f) val = 0.0f;                          // 下限保護防溢位
  if (val > 255.0f) val = 255.0f;                      // 上限保護防溢位
  return static_cast<uint8_t>(lroundf(val));           // 四捨五入回傳 8 位元 PWM 值
}

void computeRainbowCycle(uint32_t elapsedMs, uint8_t &outRed, uint8_t &outGreen, uint8_t &outBlue) { // 計算 360° 七彩霓虹輪轉 RGB
  float hueDeg = (static_cast<float>(elapsedMs % LOITER_RAINBOW_CYCLE_MS) /
                  static_cast<float>(LOITER_RAINBOW_CYCLE_MS)) * 360.0f; // 依經過時間換算目前色相角度 (0° ~ 360°)
  float x = 1.0f - fabsf(fmodf(hueDeg / 60.0f, 2.0f) - 1.0f); // 計算 HSV 轉 RGB 的中間色通道比例

  float r1 = 0.0f, g1 = 0.0f, b1 = 0.0f;               // 宣告歸一化 RGB 三通道變數 (0.0 ~ 1.0)
  if (hueDeg < 60.0f) {                                // 0° ~ 60°：紅 -> 黃
    r1 = 1.0f; g1 = x;    b1 = 0.0f;
  } else if (hueDeg < 120.0f) {                        // 60° ~ 120°：黃 -> 綠
    r1 = x;    g1 = 1.0f; b1 = 0.0f;
  } else if (hueDeg < 180.0f) {                        // 120° ~ 180°：綠 -> 青
    r1 = 0.0f; g1 = 1.0f; b1 = x;
  } else if (hueDeg < 240.0f) {                        // 180° ~ 240°：青 -> 藍
    r1 = 0.0f; g1 = x;    b1 = 1.0f;
  } else if (hueDeg < 300.0f) {                        // 240° ~ 300°：藍 -> 紫
    r1 = x;    g1 = 0.0f; b1 = 1.0f;
  } else {                                             // 300° ~ 360°：紫 -> 紅
    r1 = 1.0f; g1 = 0.0f; b1 = x;
  }

  outRed   = static_cast<uint8_t>(lroundf(powf(r1, 1.8f) * 255.0f)); // 套用伽瑪校正並轉為紅光 PWM
  outGreen = static_cast<uint8_t>(lroundf(powf(g1, 1.8f) * 255.0f)); // 套用伽瑪校正並轉為綠光 PWM
  outBlue  = static_cast<uint8_t>(lroundf(powf(b1, 1.8f) * 255.0f)); // 套用伽瑪校正並轉為藍光 PWM
}

void processIncomingPackets(uint32_t nowMs) {          // 從佇列取出所有收到的封包並更新四態狀態機
  while (true) {                                       // 持續處理直到佇列清空
    bool       hasPkt = false;                         // 標記本次是否成功取出封包
    AuraPacket pkt    = {0, 0};                        // 暫存取出的封包內容

    portENTER_CRITICAL(&rxMux);                        // 進入臨界區安全讀取佇列
    if (rxTail != rxHead) {                            // 若佇列內尚有未處理的封包
      pkt.msgType   = rxQueue[rxTail].msgType;         // 讀取封包類型
      pkt.bootCount = rxQueue[rxTail].bootCount;       // 讀取封包序號
      rxTail        = static_cast<uint8_t>((rxTail + 1U) % RX_QUEUE_SIZE); // 推進讀取索引
      hasPkt        = true;                            // 標記已取出封包
    }
    portEXIT_CRITICAL(&rxMux);                         // 離開臨界區

    if (!hasPkt) {                                     // 若佇列已空
      break;                                           // 結束本次封包處理迴圈
    }

    lastValidPacketMs = nowMs;                         // 刷新最後一次收到合法封包的時間（重置 12 分鐘失聯計時）

    if (currentState == STATE_OFFLINE_AMBER) {         // 若原本處於開機等待或 12 分鐘失聯黃燈恆亮
      currentState = STATE_STANDBY_GREEN;              // 立即恢復為翠綠呼吸待機
      Serial.println("[STATUS] 收到偵測端封包，解除琥珀黃燈失聯警示，恢復翠綠呼吸待機。"); // 印出恢復紀錄
    }

    if (pkt.msgType == MOTION_ALERT) {                 // 若收到「有人走進辦公室」警報
      currentState       = STATE_MOTION_RED;           // 切換至滿亮度急促鮮紅快閃
      motionAlertStartMs = nowMs;                      // 記錄紅燈起算時間（重設 6 秒倒數）
      if ((nowMs - lastMotionLogMs) >= 250UL || lastMotionLogMs == 0) { // 每 250ms 最多印一次避免 5 連發洗版
        lastMotionLogMs = nowMs;                       // 更新列印節流時間戳
        Serial.printf("[ALERT] 收到 MOTION_ALERT (bootCount=%lu) -> 滿亮度急促鮮紅快閃 6 秒！\n",
                      static_cast<unsigned long>(pkt.bootCount)); // 印出警報紀錄
      }
    } else if (pkt.msgType == LOITER_ALERT) {          // 若收到「走廊停留不走」警報
      if (currentState != STATE_LOITER_CYCLE) {        // 若目前尚未在彩燈狀態
        currentState      = STATE_LOITER_CYCLE;        // 切換至 360° 七彩霓虹輪轉
        loiterAnimStartMs = nowMs;                     // 設定七彩動畫起點
      }
      loiterLastRefreshMs = nowMs;                     // 刷新 5 秒維持倒數（偵測端每 3 秒續命不中斷）
      if ((nowMs - lastLoiterLogMs) >= 250UL || lastLoiterLogMs == 0) { // 節流印出紀錄
        lastLoiterLogMs = nowMs;                       // 更新節流時間戳
        Serial.printf("[LOITER] 收到 LOITER_ALERT (bootCount=%lu) -> 360° 全彩七彩輪轉維持 5 秒！\n",
                      static_cast<unsigned long>(pkt.bootCount)); // 印出停留紀錄
      }
    } else if (pkt.msgType == HEARTBEAT_PING) {        // 若收到「3 分鐘定時報平安心跳」
      if ((nowMs - lastHeartbeatLogMs) >= 250UL || lastHeartbeatLogMs == 0) { // 節流印出紀錄
        lastHeartbeatLogMs = nowMs;                    // 更新節流時間戳
        Serial.printf("[PING] 收到 HEARTBEAT_PING (bootCount=%lu)，連線與電池狀態正常。\n",
                      static_cast<unsigned long>(pkt.bootCount)); // 印出心跳正常紀錄
      }
    }
  }
}

void updateStateTimeouts(uint32_t nowMs) {             // 非阻塞式檢查各項狀態計時是否到期
  if (currentState == STATE_MOTION_RED) {              // 若目前處於紅燈快閃
    if ((nowMs - motionAlertStartMs) >= MOTION_ALERT_DURATION_MS) { // 無號減法檢查是否已滿 6 秒
      currentState = STATE_STANDBY_GREEN;              // 恢復翠綠呼吸待機
      Serial.println("[STATUS] 6 秒急促紅燈結束，自動恢復翠綠呼吸待機。"); // 印出狀態切換
    }
  } else if (currentState == STATE_LOITER_CYCLE) {     // 若目前處於七彩輪轉
    if ((nowMs - loiterLastRefreshMs) >= LOITER_HOLD_DURATION_MS) { // 檢查是否超過 5 秒未再收到停留補發
      currentState = STATE_STANDBY_GREEN;              // 認定人員已離開，恢復翠綠呼吸待機
      Serial.println("[STATUS] 走廊停留人員已離開（5 秒未再收到停留封包），自動恢復翠綠呼吸待機。"); // 印出狀態切換
    }
  }

  if (currentState == STATE_STANDBY_GREEN &&           // 若目前為待機狀態
      (nowMs - lastValidPacketMs) >= OFFLINE_TIMEOUT_MS) { // 且已超過 12 分鐘未收到偵測端任何封包
    currentState = STATE_OFFLINE_AMBER;                // 切換至暖琥珀橘黃恆亮提醒換電池或檢查連線
    Serial.println("[WARNING] 超過 12 分鐘未收到偵測端封包，切換為琥珀橘黃恆亮失聯警示！"); // 印出失聯警告
  }
}

void renderLedOutput(uint32_t nowMs) {                 // 依目前系統狀態輸出對應的四腳 RGB 燈效
  switch (currentState) {                              // 分流處理四種視覺狀態
    case STATE_STANDBY_GREEN: {                        // 狀態 1：正常待機 -> 鮮明翠綠慢呼吸
      uint8_t greenDuty = computeBreathDuty(nowMs, STANDBY_BREATH_CYCLE_MS, 20, 255); // 計算 20~255 綠光呼吸亮度
      setRgbPwm(0, greenDuty, 0);                      // 僅點亮綠光通道
      break;
    }

    case STATE_MOTION_RED: {                           // 狀態 2：有人進入 -> 滿亮度急促正紅 4Hz 快閃
      uint32_t elapsed = nowMs - motionAlertStartMs;   // 計算進入紅燈警報後的經過時間
      bool     flashOn = ((elapsed % MOTION_FLASH_PERIOD_MS) < (MOTION_FLASH_PERIOD_MS / 2UL)); // 前半週期亮、後半週期滅
      setRgbPwm(flashOn ? 255 : 0, 0, 0);              // 輸出 255 滿亮度正紅或全滅
      break;
    }

    case STATE_LOITER_CYCLE: {                         // 狀態 3：走廊停留 -> 360° 七彩霓虹輪轉
      uint8_t redDuty = 0, greenDuty = 0, blueDuty = 0; // 宣告三通道亮度輸出變數
      computeRainbowCycle(nowMs - loiterAnimStartMs, redDuty, greenDuty, blueDuty); // 計算當前七彩色相 RGB
      setRgbPwm(redDuty, greenDuty, blueDuty);         // 同步輸出三通道混色
      break;
    }

    case STATE_OFFLINE_AMBER: {                        // 狀態 4：等待連線或失聯 -> 純暖琥珀橘黃恆亮
      setRgbPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY, OFFLINE_AMBER_BLUE_DUTY); // 輸出固定橘黃混色
      break;
    }
  }
}

void setup() {                                         // 接收端開機初始化流程
  setCpuFrequencyMhz(80);                              // 降溫關鍵 1：將 CPU 降頻至 80MHz，大幅降低發熱

  Serial.begin(115200);                                // 啟動 USB CDC 序列埠（鮑率 115200）
  delay(1200);                                         // 等待 USB 序列埠枚舉完成，確保開機資訊完整輸出

  ledcAttach(LED_RED_PIN,   PWM_FREQ_HZ, PWM_RES_BITS); // 綁定紅光 GPIO 5 至 PWM 控制器
  ledcAttach(LED_GREEN_PIN, PWM_FREQ_HZ, PWM_RES_BITS); // 綁定綠光 GPIO 4 至 PWM 控制器
  ledcAttach(LED_BLUE_PIN,  PWM_FREQ_HZ, PWM_RES_BITS); // 綁定藍光 GPIO 6 至 PWM 控制器
  setRgbPwm(255, 0, 0); delay(250);                    // 開機自檢：快閃純紅 0.25 秒確認 R 腳正常
  setRgbPwm(0, 255, 0); delay(250);                    // 開機自檢：快閃純綠 0.25 秒確認 G 腳正常
  setRgbPwm(0, 0, 255); delay(250);                    // 開機自檢：快閃純藍 0.25 秒確認 B 腳正常
  setRgbPwm(OFFLINE_AMBER_RED_DUTY, OFFLINE_AMBER_GREEN_DUTY, OFFLINE_AMBER_BLUE_DUTY); // 進入預設等待連線暖黃燈

  WiFi.mode(WIFI_STA);                                 // 啟用 Wi-Fi 工作站模式以使用 ESP-NOW
  WiFi.disconnect(false, true);                        // 關閉路由器自動連線
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE); // 鎖定固定無線頻道為第 1 頻道

  receiverMacStr = WiFi.macAddress();                  // 讀取並儲存本機 Wi-Fi MAC 位址
  Serial.println();                                    // 換行分隔開機輸出
  Serial.println("========================================"); // 印出開機標題分隔線
  Serial.println("AuraPing Desk Receiver 已啟動（雙 PIR 四態 + 四腳 RGB 升級版）"); // 印出韌體名稱
  Serial.print("Receiver MAC Address: ");              // 印出 MAC 標籤
  Serial.println(receiverMacStr);                      // 印出真實 MAC 位址供偵測端配對
  Serial.printf("CPU Frequency: %lu MHz\n", static_cast<unsigned long>(getCpuFrequencyMhz())); // 印出目前降頻後時脈
  Serial.println("========================================"); // 印出結尾分隔線

  if (esp_now_init() != ESP_OK) {                      // 初始化 ESP-NOW 協定
    Serial.println("[ERROR] ESP-NOW 初始化失敗，2 秒後自動重啟..."); // 若失敗印出錯誤訊息
    delay(2000);                                       // 等待 2 秒
    ESP.restart();                                     // 自動重啟晶片自癒
  }
  esp_now_register_recv_cb(onDataRecv);                // 註冊 ESP-NOW 封包接收回呼函式

  WiFi.setTxPower(WIFI_POWER_8_5dBm);                  // 降溫關鍵 2：接收端無需高發射功率，降至 8.5dBm 防發熱
  esp_wifi_set_ps(WIFI_PS_MIN_MODEM);                  // 啟用數據機輕度省電模式
  esp_err_t intvErr = esp_wifi_connectionless_module_set_wake_interval(100); // 設定無連線間歇收訊週期為 100ms
  esp_err_t winErr  = esp_now_set_wake_window(55);     // 每 100ms 開啟射頻監聽 55ms、休眠 45ms（大幅降溫）
  Serial.printf("[PM] 無連線射頻間歇省電設定: interval=%d, window=%d\n", intvErr, winErr); // 印出省電設定結果

  uint32_t bootNowMs = millis();                       // 取得開機完成時間戳
  lastValidPacketMs  = bootNowMs;                      // 初始化最後收訊時間戳
  lastMacPrintMs     = bootNowMs;                      // 初始化補印 MAC 計時起點
  currentState       = STATE_OFFLINE_AMBER;            // 開機預設停在暖黃燈等待偵測端連線
}

void loop() {                                          // 主迴圈（50Hz 非阻塞輪詢，長時運行零記憶體洩漏）
  uint32_t nowMs = millis();                           // 讀取目前系統毫秒時間戳

  if (Serial.available() > 0) {                        // 若序列埠收到使用者測試指令
    char cmd = static_cast<char>(Serial.read());       // 讀取指令字元
    while (Serial.available() > 0) {                   // 清空後續換行或多餘字元
      char extra = static_cast<char>(Serial.read());   // 讀取剩餘緩衝字元
      if (cmd == '\r' || cmd == '\n') {                // 若第一個字元是換行符，改採下一個有效字元
        cmd = extra;
      }
    }
    if (cmd == '1') {                                  // 輸入 '1'：手動測試綠燈待機
      currentState      = STATE_STANDBY_GREEN;
      lastValidPacketMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 1：鮮明翠綠呼吸（正常待機）");
    } else if (cmd == '2') {                           // 輸入 '2'：手動測試 6 秒紅燈快閃
      currentState       = STATE_MOTION_RED;
      motionAlertStartMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 2：滿亮度急促鮮紅快閃（6 秒後自動回綠燈）");
    } else if (cmd == '3') {                           // 輸入 '3'：手動測試 5 秒七彩輪轉
      currentState        = STATE_LOITER_CYCLE;
      loiterAnimStartMs   = nowMs;
      loiterLastRefreshMs = nowMs;
      Serial.println("[TEST] 手動切換至狀態 3：360° 全彩七彩霓虹輪轉（5 秒後自動回綠燈）");
    } else if (cmd == '4') {                           // 輸入 '4'：手動測試失聯暖黃燈恆亮
      currentState = STATE_OFFLINE_AMBER;
      Serial.println("[TEST] 手動切換至狀態 4：失聯暖琥珀橘黃恆亮（收到真實封包即自動恢復）");
    } else {                                           // 輸入其他任意字元（如 'm'）：回傳接收端 MAC
      Serial.print("Receiver MAC Address: ");
      Serial.println(receiverMacStr);
    }
  }

  if (macPrintCount < 15 && (nowMs - lastMacPrintMs) >= 2000UL) { // 開機前 30 秒每 2 秒補印一次 MAC 方便配對腳本抓取
    lastMacPrintMs = nowMs;                            // 更新上次補印時間
    macPrintCount++;                                   // 累加補印次數
    Serial.print("Receiver MAC Address: ");            // 印出 MAC 標籤
    Serial.println(receiverMacStr);                    // 印出真實 MAC 位址
  }

  processIncomingPackets(nowMs);                       // 步驟 1：處理所有已收到的無線封包
  updateStateTimeouts(nowMs);                          // 步驟 2：檢查 6 秒紅燈／5 秒彩燈／12 分鐘失聯是否逾時
  renderLedOutput(nowMs);                              // 步驟 3：更新 RGB 模組 PWM 亮度與色彩

  delay(20);                                           // 降溫關鍵 3：以 50Hz 節流並讓出 CPU 進入 FreeRTOS Idle 省電休眠
}
