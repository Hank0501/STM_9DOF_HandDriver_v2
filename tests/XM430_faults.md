# XM430 容錯與停機驗收

**目前未覆寫的建置已開放三種模式的 CRC 容錯。** [hand_policy.h](../My_Hand/hand_policy.h) 的 500 mA 與連續 2 次尚未經本機構實測。首次上板請明確設定 `HAND_DXL_MODE_MASK=0`，讓第一次回授失敗就停機。機器手指定 `DXL_RECOVERY_MANUAL`，保留既有的線路靜默檢查與復原時限。請將韌體及 XM430_STM_Library（配對版本 `1b5736a`）一起 Rebuild。上位機需更新 ID 100、101、102 和 15。

## 1. 上板前

- 確認機構已固定、卸載、手指行程無人員或障礙物，並具備與 STM32、USART6 無關的斷能手段。上電後程式會自動啟用扭矩，預設 PA0 觸發韌體急停，停機命令仍依賴 STM32 與馬達通訊。先在模擬馬達上做失聯、超時和硬體 Alert，再到空載機構。不要用暫停 CPU 或帶電拔插來製造錯誤。參考 [ROBOTIS 供電與操作警告](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#specifications)。
- 確認機器手使用電流模式，Drive Mode 的 Torque On by Goal Update 已關閉。故障時會保留最後一筆正常命令，直到新的零命令或停扭矩指令送達。斷線時兩者皆可能失敗。本次沒有啟用馬達 Bus Watchdog。
- 確認 Keil 的編譯選項、4 KiB 堆疊餘量、TIM2 1 MHz、TIM6 1700 µs、USART6 4.5 Mbps 設定與 CAN 100 kbit/s。先跑[離線測試](README.md)，確認正常回放摘要無變化。用新 AXF 載入 Watch。
- 在 Keil 的 Options for Target → C/C++ → Define 加入下表的覆寫值。每次改參數都要完整重建並記錄組態，勿只改單一來源檔。移除覆寫會回到全模式、500 mA、連續 2 次。

## 2. 控制策略與設定

| 巨集 | 預設 | 調整原則 |
|---|---:|---|
| `HAND_DXL_MODE_MASK` | 7 | 位元值 1 允許 Idle、2 允許位控、4 允許力控，將要開放的值相加。0 關閉容錯。前一輪和當輪的三指模式都要符合 |
| `HAND_DXL_MAX_HOLD_MA` | 500.0f | 上一次成功寫入時九軸電流命令的最大絕對值，單位 mA，使用量化前的值。−500 mA 符合，501 mA 超限。只決定讀取失敗時能否略過，正常輸出仍依馬達 Current Limit 檢查 |
| `HAND_DXL_ALLOW_TIMEOUT` | 0 | 0 僅容許 CRC，1 另允許接收逾時。先量測遲到回覆。DMA 停收失敗永遠不能略過 |
| `HAND_DXL_MAX_CONSECUTIVE_ERRORS` | 2 | 單看次數，連續第 3 次超限。實際仍受下方 4300 µs 限制。完整讀取、運算和寫入成功才歸零 |
| `HAND_DXL_WINDOW_MS` | 1000 | 滑動窗口，距現在恰好 1000 ms 的事件已到期 |
| `HAND_DXL_MAX_WINDOW_ERRORS` | 4 | 窗口內第 5 次停機，成功一輪不清除窗口。若同時達到兩個門檻，優先報連續超限 |
| `HAND_DXL_QUIET_US` | 300 | 運轉中觀察的連續安靜時間，單位 µs。需超過實測的異常包間空隙並保留裕量 |
| `HAND_DXL_MAX_STALE_US` | 4300 | 容錯期間限制兩筆有效回授間隔、兩次正常電流寫入完成間隔，單位 µs。這是軟體判斷界限，不保證在此時間內已停電流 |

**兩次略過與時限的關係**　1,700 µs 一輪，略過一輪後正常更新間隔約 3,400 µs，略過兩輪後約 5,100 µs。後者超過 4,300 µs。若兩次 CRC 都符合略過條件，在模擬中第二次後仍為等待恢復，前景輪詢到回授時限便鎖定 `0x0203`，無須第三次 CRC。實際先觸發的保護取決於回覆、排程及寫入時間。調高次數不會延長時限。先量測機構可承受的維持時間，再決定是否調整時限。

**上板覆寫組態**　下表各列獨立使用。切換組態時替換前一組 Define 並完整重建。

| 驗收步驟 | Keil Define | 預期結果 |
|---|---|---|
| 1～2 停機基準 | `HAND_DXL_MODE_MASK=0` | 第一次 CRC 即停機，`0x0206` |
| 3～4 Idle | `HAND_DXL_MODE_MASK=1,HAND_DXL_MAX_HOLD_MA=0.0f,HAND_DXL_MAX_CONSECUTIVE_ERRORS=1` | 全零輸出可略過一次 CRC，連續第 2 次報 `0x0201` |
| 5 逾時試驗 | 以上 Idle 組態經量測後另加 `HAND_DXL_ALLOW_TIMEOUT=1` | 停收成功及其餘條件都符合時，才允許略過接收逾時 |

第一輪成功控制前、開機、寫入失敗、UART 或 DMA 錯誤、硬體 Alert、格式或 ID 異常、漏拍、運算或寫入逾期都不允許跳過。Fast CRC 須收到預期位元組數。

允許略過時丟棄當輪，不更新回授、ESO、軌跡、Ramp 或正常電流命令。前景暫緩分派 CAN，由 [Hand_MonitorDxlRecovery](../My_Hand/hand_fault.c#L131) 取樣 UART、DMA 與遲到資料，檢查回授與輸出時效。下一個 TIM6 到期時，[Hand_TryRecoverDxlBus](../My_Hand/hand_fault.c#L149) 再次取樣，確認安靜時間和控制模式符合條件才嘗試一次復原，失敗即鎖定。恢復時以兩筆有效回授完成時間差計算速度，重新設定 ESO 歷史，軌跡僅前進一拍。一般輪維持原本的控制運算。

## 3. 量測與驗收順序

1. **基準**　用停機基準組態，分別測 Fast 和 Standard（[app.c](../My_App/app.c) 的 `HAND_TRY_FAST_SYNC_READ` 設為 false 可強制 Standard）。用邏輯分析儀觀察 USART6 TX、RX 與 PD15。記錄最晚回覆、包間空隙、寫入完成時間以及不同 CAN 負載。核對相對 TIM6 預定時刻，讀取需在 850 µs 前完成，計算需在 1450 µs 前完成，寫入需在 1630 µs 前完成。正常且無警告時，Ping 預期八個零。
2. **先驗證停機**　在模擬馬達或可控的協定測試台上，等第一筆正常電流寫入後，改壞一次回覆的末尾 CRC。停機基準組態應鎖定 0x0206。檢查正常輸出停止、九軸零目標寫入及讀回，記錄從錯誤到首筆停止指令的時間。測試台可令單軸拒絕零命令，應觸發關扭矩備援。停機後送模式、軌跡、力命令及清警告，確認不產生 DXL 指令。重複 Ping 應取得同一份故障。錯誤排除後人工 Reset。若馬達仍啟用，韌體僅接受已通過設定檢查、電流模式且讀回零目標的軸，先關扭矩並確認後重新初始化。
3. **單次故障**　改用上表的 Idle 組態，三指 Idle、前一輪輸出全零，第一個正常控制輪完成後再注入一次 CRC。預期當輪無正常寫入，下一輪只有一筆新讀取、一次計算與一次寫入。不得多等 6 ms、補寫舊命令或誤收遲到資料。正常恢復後 ID 101 應為 `00 00 00 09 00 00 00 00`（無其他警告）。送 ID 15、B0 = 0x80 再查，警告清除，歷史統計不變。
4. **超限**　保持上表的 Idle 組態，每組先 Reset 並等待正常控制。連續兩輪損壞 CRC，預期 0x0201。另一次試驗在一秒內交替送五次損壞和四次有效回覆，預期第 5 次報 0x0202。第 1 次與第 5 次間隔達一秒、其餘未超限時，應繼續。測試時即使清除 Warning 也必須維持原門檻。
5. **遲到回覆與 Timeout**　以測試台延遲後續馬達回覆，安靜時間不足應報 0x0204，禁止發送新的讀取。分別記錄 Fast、Standard 中段 CRC、最後一顆 CRC、截斷、整包不回的波形。只有在最晚回覆與停收時序可預測後，才加入 `HAND_DXL_ALLOW_TIMEOUT=1` 重測。若實機常見 `rxStopResult=10`，先排查 DMA 取消時間，不要提高容許次數。
6. **位控與力控**　先在有支撐且受限的測試條件下量測可容許的電流與維持時間。逐步調整模式遮罩與 `HAND_DXL_MAX_HOLD_MA`，測試速度、ESO、恢復第一筆電流、接觸力、位移與釋放風險。在上一筆有非零輸出的狀態下，漏一輪可能使更新間隔由 1.7 ms 增至約 3.4 ms 加抖動。若無法在已驗證的時間與電流界限內恢復，該模式保持關閉。

### PA0 外部急停驗收

先確認整個 Target 使用 [`APP_BUTTON_ESTOP_ENABLE=1`](../README.md#pa0-急停開關) 並完整重建。關閉時僅供[隔離測試](README.md#pa0-外部急停測試)，按下仍會使 `exc_btn_isPressed` 成為 `true`，無法藉此判斷急停是否啟用。

- 在模擬馬達或受控測試台上，分別測試開機按住、兩段等待、扭矩逐軸啟用、正常控制及 CRC 復原期間按下。每次確認能安全重啟後才放開按鈕並 Reset。啟動期間應中止後續啟用，正常控制時應在前景偵測後停止下達一般電流命令。
- 同步擷取 PA0、USART6 TX／RX、PD15 與四燈。分別記錄上升沿到首筆停機命令、最後一軸確認、四燈首次同時亮起的時間。在高 CAN 負載與馬達通訊逾時下重測。檢查未按下時有無雜訊誤觸發，短按放開後事件仍須保留。
- 確認 CAN 可用時只嘗試一次 ID 100。放開、再次按下及送 ID 15 後，ID 101 仍應回報 `0x0601`，且無新馬達交易。若按下前已鎖定其他故障，原故障應保持不變。
- 沒有其他警告且九軸零目標讀回成功時，預期 `03 01 06 00 00 00 00 0E`。直接關扭矩並全數確認時，末兩個 byte 為 `FF 01`。若曾送零命令後改走關扭矩且全數確認，末兩個 byte 為 `FF 17`。另量測機構動作與實際電流。

### LED 量測

沿用上述模擬馬達或測試台，以示波器或邏輯分析儀擷取 PD11～PD14，另觀察 PD15 的通訊切向。韌體假設 LED 高電位亮，正常控制時四腳皆低。

- **允許略過的 CRC**　用 PD11 上升緣觸發。進入 `DEGRADED` 後，PD11 持續為高，PD12～PD14 維持低電位。若連續略過兩輪，PD11 中間不得拉低。即使 `recoveryPending` 已清除，也要等新回授、運算與電流寫入都成功，回到 `RUNNING` 時 PD11 才拉低。沒有額外的亮燈延遲。
- **停機**　從 `DEGRADED` 轉入停機時，PD11 維持高電位。進入 `HALTED` 時四腳先同時為高，之後每 250 ms 同步切換一次。重複 Ping 不應重啟閃爍週期，Bus-off 期間也應持續閃爍。馬達停機結果仍須核對 `status.stopFlags`。
- **底層錯誤**　在測試台模擬 GPIO 初始化前的時鐘設定失敗，或停機後診斷 CAN 啟動失敗。進入 `Error_Handler()` 後，PD11～PD14 應持續為高，PD15 不受燈號操作影響。

### Keil Watch

下列欄位都在 `hand_control` 內。使用非停止式觀察，波形時間由邏輯分析儀核對。

| 欄位 | 用途 |
|---|---|
| `dxlComm.totalReadErrors / crcErrors / timeoutErrors / frameErrors` | 控制期間 DXL 回授讀取失敗累計及分類。啟動交易另看 `fault.dxlDiag` |
| `dxlComm.recoveryPending` | 略過讀取後等待 DXL 匯流排復原。匯流排復原成功即清除，完整控制輪是否恢復另看 `status.state` |
| `dxlComm.windowErrors / consecutiveErrors / recoveryCount` | 窗口、連續次數及完整恢復輪數 |
| `dxlComm.lastErrorDiag` | 故障讀取原始結果、rxStopResult、rxBytes、receivedMask、uartError。Fast 群組 CRC 不能由零遮罩推定故障軸 |
| `dxlComm.lastErrorUs / lastActivityUs / quietUs` | 讀取失敗時間、最後一次觀察到線路或硬體尚未安靜的時間、最近安靜時長。時間戳按無號 32 位差值處理 |
| `dxlComm.previousPeakMa / previousAllowed` | 最近一次成功傳送的命令峰值及當時是否符合容錯條件 |
| `dxlComm.lastRecoverySampleUs / lastRecoveryOutputGapUs / maxSampleUs` | 最近一次成功恢復時的取樣及電流命令間隔，以及歷史最大取樣間隔 |
| `status`、`fault.source / dxlResult / dxlDiag` | 對外診斷及首次鎖定原因。停機 I/O 不得覆寫首次故障 |
| `stop.zeroCurrentWriteResult / zeroCurrentMask / fallbackUsed / torqueOffMask` | 零命令傳送結果、零目標讀回、是否改走關扭矩、實際關扭矩讀回 |

**調整順序**　先找出最晚殘留回覆及空隙上限，再決定安靜時間。安靜時間必須容得下最壞情況的停收和回覆延遲，並在下一拍前有足夠時間觀察。若兩項不能兼顧，關閉該類容錯。接著用測得的電流命令間隔和機構允許的維持時間設定 stale 上限。若增加連續次數，N 次略過後兩筆正常命令間隔約為 (N+1) × 1700 µs 加抖動，stale 限制仍優先。頻繁超限請先查供電、線路、切向及 UART 波形。

## 4. CAN 解碼

CAN 通訊請另看 [`app_can.health`](../Hand_fault_handling.md#can-通訊狀態與故障明細)。收到 `0x0501` 時，`faultDetail` 的 1、2、3 分別表示 FIFO0 溢位、RX 佇列滿、硬體取幀失敗。收到 `0x0502` 時，4、5 分別表示提交失敗、等待逾時。這些明細只供 Watch 查閱。ID 100／101 的 B5 只傳送 `status.dxlDetail`，CAN 收發故障時為 0。

以下 ID 為十進位。採標準資料框，ID 0 Ping 的 DLC 可為 0 或 8。ID 100 為停機處置結束後的一次傳送嘗試，ID 101 為 Ping 回覆。兩者均為 8 bytes，多 byte 欄位低位在前。事件可能因匯流排故障或傳輸失敗遺失，主控應支援重送 Ping 與失聯判定。早期 HAL 故障、CAN 無法啟動或 Bus-off 時無法保證回覆。

| 欄位 | 內容 |
|---|---|
| B0 | 0 正常、1 等待恢復、2 處理停機、3 已鎖定、4 初始化。過渡期間未必能即時回覆 |
| B1～2 | 首次 Error，0 代表無致命錯誤 |
| B3～4 | 整手 Warning。0x01 CRC、0x02 RX Timeout、0x04 封包格式、0x08 已恢復、0x10 TX 佇列丟包、0x20 無效 DLC、0x40 保留、0x80 任一關節仍有警告 |
| B5 | DXL 詳細碼，0 無、7 RX Timeout、8 UART、10 DMA 停收、13 CRC、19 Alert、20 Deadline、21 Recovery、23 Limit。數值見 [HandDetailCode](../My_Hand/hand_status.h)，轉換見 [detail_code](../My_Hand/hand_fault.c) |
| B6～7 | 停機結果。bit 0～8 對應各軸已讀回 Torque Off，bit 9 已嘗試零電流，bit 10 零命令傳輸完成，bit 11 九軸已讀回零目標，bit 12 已轉入關扭矩備援 |

[AppCan_EncodeStatus](../My_App/app_can_codec.c) 直接把 `status.dxlDetail` 寫入 B5。手指控制失敗時，B1～2 為 `02 04`（`0x0402`），B5 為 `00`（`HAND_DETAIL_NONE`）。請查 `fault.fingerIndex` 和 `fault.fingerResult` 區分模式無效與力投影失敗。若尚未綁定整手狀態，ID 101 的 B0 回報初始化中（4）。

ID 102 的 B0～4 維持手指資料，B5～7 保留且固定為 `00 00 00`。ID 103 維持原格式。在正常運轉時檢查 ID 102 的保留欄位。啟用急停並按下 PA0 後只提供停機診斷，ID 100／101 的 B3 bit 6 應維持為 0。

拇指佇列滿時，先在 Watch 確認 `hand_control.status.warningFlags` 的 bit 7（`HAND_WARN_FINGER`）已為 1，再送 Ping。ID 101 的 B3～4 應與組包時的 `warningFlags` 相同，拇指 ID 102 的 B4 對應關節位元與該關節 ID 103 的 B6 bit 0 也應為 1。可對照[離線回放](test_replay.c#L240)。

ID 15 的 B0 bit 7（`CAN_CLEAR_HAND_WARNING`）僅清整手累積警告，保留 `txDropCount`、`invalidFrameCount` 及關節警告。bit 0～2 清除所選手指的關節警告並將軌跡進度歸零。清除最後一個關節警告後，下一筆 Ping 回覆的 B3 bit 7 應為 0。停機時 ID 15 無效。

一般 TX 佇列滿會丟棄當筆並告警，持續 100 ms 無法將待送幀交給 Mailbox 則停機。一般控制僅接受標準資料框並檢查最小 DLC。

| Error（十六進位） | 原因 |
|---|---|
| 0101 / 0102 / 0103 | 辨識或初始化 / 設定 / 扭矩啟用 |
| 0201 / 0202 / 0203 | 連續超限 / 窗口超限 / 回授或舊輸出已逾時 |
| 0204 / 0205 / 0206 | 復原條件不符或失敗 / 寫入失敗 / 不允許略過的讀取失敗 |
| 0301 / 0302 | 硬體 Alert / 電流或資料超限 |
| 0401 / 0402 / 0403 | 漏拍或階段逾期 / 運算無效 / 計時器啟動失敗 |
| 0501 / 0502 / 0503 / 0504 | CAN RX / TX / Bus-off / 啟動失敗 |
| 0601 | PA0 外部按鈕觸發緊急停機（急停啟用時） |

例如 `03 01 02 01 00 0D 00 0E` 表示連續 CRC 超限，已鎖定並確認全手零目標。停機結果 0x0E00 表示三個零電流旗標均成立，0x17FF 表示曾送零命令、未確認全部目標，備援後已確認九軸 Torque Off。若 bit 11 未設且低九位未滿 0x01FF，主控須視為未完整確認並採取獨立保護。

**零目標和實際輸出分開驗證。** 韌體以 [Goal Current(102)](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#goal-current102) 讀回確認，成功時保留 Torque Enable。用測試台量測實際電流與機構動作。馬達 Alert、裝置錯誤、尚未完成扭矩啟用後的回授等情形走關扭矩路徑。若通訊已失效，兩種命令都可能無法送達。故障停機仍可能等待 6 ms 安靜時間（每次上限 15 ms）及逐軸讀回，4.3 ms 參數不涵蓋這段時間。
