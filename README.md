# AuraPing — 無聲無線走廊動態指示系統

> 一款基於 ESP-NOW 與 ESP32-C3 SuperMini 的極致省電無線呼吸燈提示系統：當走廊有人靠近時，辦公桌端的柔光呼吸燈會即時無聲變色提醒，全程免連公司 Wi-Fi、零干擾、防過熱。

---

## 📁 專案目錄結構

```text
AuraPing-ESP32/
├── receiver/
│   └── receiver.ino       # 辦公桌接收端韌體（PWM 呼吸燈、ESP-NOW 接收、防過熱省電）
├── transmitter/
│   └── transmitter.ino    # 走廊偵測端韌體（AM312 PIR 喚醒、深度休眠、15 分鐘心跳）
├── LIST                   # 硬體零件採購清單
├── issue                  # 機構設計與實作疑難排解紀錄
└── README.md              # 系統架構、最終接線與燈效說明
```

---

## 🔌 硬體架構與最終接線對照表

開發板型號皆為 **ESP32-C3 SuperMini**（編譯設定：`esp32:esp32:esp32c3:CDCOnBoot=cdc`）。

### 1. 走廊偵測端（`transmitter/transmitter.ino`）

* **供電方式**：3 節 AA 電池盒（4.5V）正極接 `5V`、負極接 `GND`（嚴禁超過 6V）。
* **核心策略**：平時處於 `esp_deep_sleep_start()` 深度休眠；由 `GPIO 3` 高電位外部喚醒（有人經過連發 3 次 `MOTION_ALERT`，等待 `GPIO 3` 變回 `LOW` 後立刻關閉射頻並休眠）與 **15 分鐘（900 秒）** 定時器喚醒（連發 3 次 `HEARTBEAT_PING` 報平安）。

| 模組 / 電源 | 腳位名稱 | 連接至 ESP32-C3 SuperMini | 備註 |
| :--- | :--- | :--- | :--- |
| 3 節 AA 電池盒 (4.5V) | 正極 (`+`) | `5V` | 切勿使用 4 節電池（>6V 會損壞穩壓 IC） |
| 3 節 AA 電池盒 (4.5V) | 負極 (`-`) | `GND` | 與感測器共地 |
| AM312 PIR 感測器 | `VCC` | `3V3` | 3.3V 供電 |
| AM312 PIR 感測器 | `GND` | `GND` | 接地 |
| AM312 PIR 感測器 | `OUT` | `GPIO 3` | 高電位觸發深度休眠外部喚醒 |

### 2. 辦公桌接收端（`receiver/receiver.ino`）

* **供電方式**：5V USB Type-C 插電供電。
* **防過熱降功耗**：啟動 ESP-NOW 後套用 `WiFi.setTxPower(WIFI_POWER_8_5dBm)` 與 `esp_wifi_set_ps(WIFI_PS_MIN_MODEM)`，大幅降低晶片待機發熱。
* **LED 保護**：紅光腳（R）與綠光腳（G）皆須各自串聯一顆 `220Ω` 限流電阻。

| 元件 | 腳位名稱 | 連接至 ESP32-C3 SuperMini | 備註 |
| :--- | :--- | :--- | :--- |
| 共陰極紅綠雙色 LED | 共陰極（最長腳） | `GND` | 共陰極接地 |
| 共陰極紅綠雙色 LED | 紅光腳（R） | `GPIO 5`（經 `220Ω` 電阻） | 動態警告 / 混光用 |
| 共陰極紅綠雙色 LED | 綠光腳（G） | `GPIO 4`（經 `220Ω` 電阻） | 正常待機 / 混光用 |

---

## 💡 PWM 呼吸燈狀態說明（非阻塞 `millis()` 控制）

| 燈號表現 | 使用腳位 | 系統狀態 | 觸發條件與行為 |
| :--- | :--- | :--- | :--- |
| **綠燈慢呼吸**（3.0 秒週期） | `GPIO 4` | **正常待機** | 開機預設狀態，或距離上次收到合法封包未滿 **35 分鐘**。 |
| **紅燈急促呼吸**（0.8 秒週期） | `GPIO 5` | **走廊有人靠近** | 收到 `MOTION_ALERT` 時觸發 **15 秒** 紅燈警告後自動恢復綠燈；內建 `#define ENABLE_EXIT_COOLDOWN true`（**3 分鐘** 防訪客離開二次誤觸冷卻）。 |
| **琥珀黃燈慢呼吸**（3.5 秒週期） | `GPIO 5` + `GPIO 4` 混光 | **偵測端失聯 / 沒電警示** | 超過 **35 分鐘** 未收到任何合法封包（代表電池耗盡或訊號失聯）；收到新封包後自動恢復正常狀態。 |

---

## 🛠️ 編譯與燒錄設定（`arduino-cli`）

* **開發板 FQBN**：`esp32:esp32:esp32c3:CDCOnBoot=cdc`
* **序列埠鮑率**：`115200`（開機自動印出 `Receiver MAC Address`，供 `transmitter.ino` 填入 `receiverMacAddress[]` 完成點對點綁定）
* **若深度休眠中的板子抓不到序列埠**：按住 `BOOT` 鍵不放 $\rightarrow$ 短按一下 `RESET` 鍵放開 $\rightarrow$ 再放開 `BOOT` 鍵，即可進入下載模式進行燒錄。
