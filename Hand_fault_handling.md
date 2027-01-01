# 九軸機器手的錯誤處理與狀態判讀

## 整手狀態與啟動

**要知道機器手目前處於哪個狀態，在 Keil Watch 查看 `hand_control.status.state`。**

[`hand_control`](My_App/app.c#L16) 是整手的 `HandControlContext`，其中的 [`status`](My_Hand/hand_control.h#L54) 是 `HandStatus` 結構。[`state`](My_Hand/hand_status.h#L95) 欄位的型別是 [`HandRunState`](My_Hand/hand_status.h#L8)，共有五個狀態。下表按開機後可能遇到的順序排列，數值也用於 [CAN ID 100／101 的 B0](My_App/app_can_codec.c#L108)。

|  值 | `hand_control.status.state` | 意義與進入時機                                                                                                                                                |
| --: | --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
|   4 | `HAND_STATE_INITIALIZING`   | **初始化中。** [開機初值](My_App/app.c#L18)。韌體正在檢查馬達、設定控制器、啟用扭矩或啟動 CAN 與計時器。                                                      |
|   0 | `HAND_STATE_RUNNING`        | **正常控制。** [App_Init()](My_App/app.c#L105) 成功完成，或 [Hand_Step()](My_Hand/hand_control.c#L127) 在復原後完成一整輪讀取、運算與寫入並通過時限檢查。     |
|   1 | `HAND_STATE_DEGRADED`       | **暫時略過控制。** [Hand_OnReadError()](My_Hand/hand_fault.c#L211) 判定這次回授讀取失敗可以容忍。本輪不送新電流，等待通訊及控制復原。                         |
|   2 | `HAND_STATE_STOPPING`       | **停機處理中。** [latch()](My_Hand/hand_fault.c#L79) 首次鎖定致命故障時立即設定。此刻停機命令可能還沒送出。                                                   |
|   3 | `HAND_STATE_HALTED`         | **已結束停機處置。** [Hand_StopOnFault()](My_Hand/hand_fault.c#L257) 已記錄處置結果。即使馬達沒有回覆也會進入此狀態，須另查 `hand_control.status.stopFlags`。 |

下文省略 `HAND_STATE_` 前綴。常見的狀態轉換如下。

```text
正常開機    INITIALIZING → RUNNING
復原成功    RUNNING → DEGRADED → RUNNING
致命故障    INITIALIZING、RUNNING 或 DEGRADED → STOPPING → HALTED
```

**`state` 表示目前階段，`errorCode` 記錄首次致命故障，`warningFlags` 保存整手累積警告與關節警告摘要。** 例如回授發生一次 CRC 錯誤且允許略過時，`state` 會變成 `DEGRADED`，`errorCode` 仍為 0。復原成功後，`state` 回到 `RUNNING`，先前的 CRC 警告仍可查到。

## PA0 外部急停

[急停開關](README.md#pa0-急停開關) `APP_BUTTON_ESTOP_ENABLE` 預設為 `1`。設為 `0` 時仍執行下列第 1 步，`Board_ButtonStopRequested()` 取樣後固定回傳 `false`。兩段等待改由 `HAL_Delay()` 完整執行。按鈕不設定任何警告或錯誤，也不阻止馬達啟用。其他故障的檢查、停機和診斷維持原樣。

以下為啟用時的流程。

1. PA0（K1）為下拉輸入，只有上升沿觸發 EXTI0。[板級程式](Core/Src/main.c) 在中斷內只將 `exc_btn_isPressed` 設為 `true`。`Board_ButtonPressed()` 也會鎖存高電位，涵蓋 Reset 時已按住的情況。沒有軟體去彈跳延遲，短脈衝也可能觸發。
2. `App_Init()` 在建立九軸群組前將 `buttonPressed` 綁定到 `Board_ButtonStopRequested()`。從 `Hand_Prepare()` 開始，前景在啟動、逐軸啟用扭矩、控制各階段、通訊復原及 CAN 處理之間檢查事件。兩段開機等待（500 ms、100 ms）遇到按鈕會提前結束。進行中的阻塞式交易仍須等待返回或逾時。
3. 若尚未鎖定故障，`Hand_Fail(h, HAND_FAULT_BUTTON, DXL_OK)` 使狀態進入 `STOPPING`。App 依[標準流程](#停機流程與確認結果)停機，保留原有警告與首次故障。停機後放開、再按或送 ID 15 均不會重新啟動。確認可安全開機後放開按鈕，再人工 Reset。

無其他警告且九軸零目標確認成功時，ID 100／101 內容為 `03 01 06 00 00 00 00 0E`。若尚未完成扭矩啟用後的回授（`controlReady == false`），直接關扭矩且九軸均確認時為 `03 01 06 00 00 00 FF 01`。B5 為零表示這筆故障未附 DXL 錯誤。確認處置結果請看 B6～7，並另行量測實際電流及機構動作。

## 錯誤發生後的三種處理結果

| 處理結果                                  | 常見情境                                                 | 控制與 CAN 會怎麼做                                                                                         |
| ----------------------------------------- | -------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| [繼續運行](#繼續運行)                     | CAN 命令長度不符，或 DXL 回授偶發 CRC 錯誤且符合容錯條件 | 無效命令直接丟棄，維持 `RUNNING`。略過控制時進入 `DEGRADED`，暫緩處理一般 CAN 命令。                        |
| [停機與 CAN 診斷](#停機與-can-診斷)       | 馬達 Alert、手指運算失敗、復原超時、CAN 收發故障         | 從 `STOPPING` 進入 `HALTED`。停止正常控制，CAN 可用時嘗試發送故障事件並回覆 Ping。                          |
| [進入 Error_Handler](#進入-error_handler) | 初始化時鐘或周邊失敗，或停機後無法啟動診斷 CAN           | 關閉一般中斷並停在無限迴圈。`Error_Handler()` 沒有專屬狀態碼，`state` 可能仍為 `INITIALIZING` 或 `HALTED`。 |

**收不到 Ping 回覆，如何分辨？** 在除錯器先看程式是否仍會回到 `App_Poll()`，再看 `hand_control.status.state`。`DEGRADED` 期間 Ping 可能還在排隊，`HALTED` 期間若遇到 Bus-off，`service_halted_can()` 仍會被呼叫，但無法回覆。

「前景」指 [main()](Core/Src/main.c#L105) 呼叫的 `App_Init()`、`App_Poll()` 及其子函式。下文省略 [hand_control](My_App/app.c#L16) 前綴，例如 `fault` 指 `hand_control.fault`，`stop` 指 `hand_control.stop`。CAN 通訊紀錄另在 `app_can.health`。索引從 0 起算，CAN ID 為十進位，`0x` 表示十六進位。

**直接查閱**　[復原流程](#dxl-回授復原流程) · [八個容錯參數](#hand_policy-如何影響復原) · [誰呼叫停機](#誰在故障後呼叫停機) · [變數與狀態碼速查](#變數與狀態碼速查) · [逐步案例](#逐步案例)

### LED 燈號判讀

[GPIO 初始化](Core/Src/gpio.c#L80) 將 PD11～PD14 拉低。以高電位點亮的接線為準，正常控制時四燈皆熄滅。PD15 用於 DXL 通訊切向，燈號操作不會寫入該腳。

| 燈號 | 觸發時機 | 判讀方式 |
|---|---|---|
| 僅 PD11 亮 | [App_Poll()](My_App/app.c#L165) 比較 `Hand_Step()` 前後的 `status.state` | 進入 `DEGRADED` 時呼叫 [Board_SetRecoveryLed(true)](Core/Src/main.c#L322)。等待復原或連續略過控制時持續亮，回到 `RUNNING` 才呼叫 `Board_SetRecoveryLed(false)`。 |
| 四燈同步閃爍 | [halt_on_fault()](My_App/app.c#L239) 完成 `Hand_StopOnFault()` | [Board_StartHaltedLeds()](Core/Src/main.c#L327) 先點亮四燈，之後由 [Board_PollHaltedLeds()](Core/Src/main.c#L334) 每 250 ms 切換一次，約 2 Hz。此時已進入 `HALTED`，馬達是否確認停機仍須查 `status.stopFlags`。 |
| 四燈恆亮 | [Error_Handler()](Core/Src/main.c#L421) | 開啟 GPIOD 時鐘並將四腳設為高電位輸出，隨後停在無限迴圈。 |

**為何不用 `recoveryPending` 控制 PD11？** [匯流排復原成功](My_Hand/hand_fault.c#L162) 就會清除 `recoveryPending`，此時整手仍是 `DEGRADED`。直到新回授、運算、電流寫入與時限檢查都通過，[Hand_Step()](My_Hand/hand_control.c#L127) 才切回 `RUNNING`。若復原失敗而停機，PD11 保持亮，進入 `HALTED` 時其餘三燈一起亮，隨後四燈同步閃爍。PD11 單獨亮起的時間隨實際復原進度而定，可用[示波器或邏輯分析儀量測](tests/XM430_faults.md#led-量測)。

## 繼續運行

### 只處理當筆異常

在正常運轉中，以下事件不會單獨觸發整手停機。控制週期照常執行，`status.state` 維持 `RUNNING`，`fault.source` 維持 `HAND_FAULT_NONE`。

| 發生什麼事             | 哪段程式處理                                                                         | 哪裡留下紀錄                                                                                                                          |
| ---------------------- | ------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------- |
| 未支援的 CAN ID        | [AppCan_ProcessFrame()](My_App/app_can.c#L36) 忽略大於 15 的 ID                      | 不設定警告，不增加無效幀計數。                                                                                                        |
| 已支援的 ID，DLC 不符  | 同一函式在解碼前丟棄該幀，不套用命令                                                 | `app_can.health.invalidFrameCount` 加一，`status.warningFlags` 加上 `0x20`。                                                          |
| 一般 TX 佇列放不下回覆 | [enqueue()](My_App/app_can.c#L26) 逐幀計數，[App_Poll()](My_App/app.c#L191) 記錄警告 | `app_can.health.txDropCount` 增加，`status.warningFlags` 加上 `0x10`。若既有待送幀持續 100 ms 無法提交，另觸發 `0x0502` 停機。        |
| 單一關節的軌跡佇列滿   | [Finger_QueuePoint()](My_Finger/finger_runtime.c#L122) 拒絕新軌跡點                  | 該關節 `warning_code[j]` 的 bit 0 與整手 `status.warningFlags` 的 bit 7（[`HAND_WARN_FINGER`](#整手與關節警告)）都設為 1，控制照常執行。 |

警告會累積。同一個警告位元也可能伴隨停機，例如 CRC 發生時先記 `0x01`，接著才判斷能否略過。清除方式見[整手與關節警告](#整手與關節警告)。

### 讀取失敗的兩條路

只有 [Hand_Step()](My_Hand/hand_control.c#L94) 內的**正常控制回授讀取**可以進入這套復原機制。九軸讀取失敗時 [Hand_ReadFeedback()](My_Hand/hand_xm430.c#L177) 保留上一份完整回授，`Hand_Step()` 把這次交易的結果交給 [Hand_OnReadError()](My_Hand/hand_fault.c#L168)。

- **可以略過**　`Hand_OnReadError()` 回傳 `true`，`Hand_Step()` 回傳 `HAND_STEP_SKIPPED`。整手進入 `DEGRADED`，這一輪不算新電流，也不重送舊命令。馬達可能繼續沿用上一個目標。
- **必須停機**　若資格不符、超限或已鎖定其他故障，`Hand_OnReadError()` 回傳 `false`，`Hand_Step()` 回傳 `HAND_STEP_FATAL`，由 [App_Poll()](My_App/app.c#L163) 呼叫 `halt_on_fault()`。

開機試讀、初始回授、正常電流寫入、單指運算失敗和漏拍都不適用讀取容錯。即使底層同樣報 CRC，開機試讀與運轉中讀取也可能走不同路徑。

### DXL 回授復原流程

前一輪決定哪筆輸出可以暫時沿用，當輪決定能否略過，下一輪才嘗試取得新回授。下表的時間、計數與復原旗標都在 `hand_control.dxlComm`。

| 時機                | 函式與工作                                                                                                                                                                                                  | 這一步完成後看什麼                                                                                                     |
| ------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| 1. 上一輪成功寫入   | [Hand_Step()](My_Hand/hand_control.c#L129) 記下寫入時間與九軸最大絕對命令電流，呼叫 [Hand_ModesAllowed()](My_Hand/hand_fault.c#L99)                                                                         | `lastOutputUs`、`previousPeakMa` 與 `previousAllowed`。第一輪成功寫入前，`previousAllowed` 為 false。                  |
| 2. 本輪讀取失敗     | [Hand_OnReadError()](My_Hand/hand_fault.c#L168) 複製 `readDiag`，更新警告和計數，依[下方條件](#hand_policy-如何影響復原)判斷                                                                                | 可略過才設 `dxlComm.recoveryPending = true`、`status.state = DEGRADED`，立即取樣一次。                                 |
| 3. 等待下一拍       | [App_Poll()](My_App/app.c#L178) 在沒有到期控制工作時反覆呼叫 [Hand_MonitorDxlRecovery()](My_Hand/hand_fault.c#L131)                                                                                         | 每次只取樣一次。追蹤 `quietUs` 並呼叫 `stale()`，資料或輸出過舊就鎖定 `0x0203`。                                       |
| 4. 下一拍開始       | [Hand_Step()](My_Hand/hand_control.c#L76) 收緊讀寫期限，呼叫 [Hand_TryRecoverDxlBus()](My_Hand/hand_fault.c#L149) 再取樣，符合條件才呼叫 `DXL_RecoverBus()`                                                 | 匯流排復原成功就清除 `recoveryPending`。此刻尚未讀取新回授，仍為 `DEGRADED`。                                          |
| 5. 讀取並套用新回授 | [Hand_ReadFeedback()](My_Hand/hand_xm430.c#L177) 成功後，[Hand_RecordFeedback()](My_Hand/hand_fault.c#L217) 計算實際間隔。[Hand_Compute()](My_Hand/hand_control.c#L140) 依 `consecutiveErrors` 選擇套用方式 | 仍有連續錯誤紀錄就用 [Hand_ApplyRecoveredFeedback()](My_Hand/hand_feedback.c#L32)。若讀取又失敗，回到第 2 步重新判斷。 |
| 6. 完成本輪         | [Hand_Step()](My_Hand/hand_control.c#L111) 確認運算、[Hand_WriteCurrents()](My_Hand/hand_xm430.c#L219) 和時限檢查都成功                                                                                     | `consecutiveErrors` 歸零、`recoveryCount` 加一、`warningFlags` 加上 `0x08`，回到 `RUNNING`。                           |

**等待時 CAN 怎麼辦？** 當輪的 `App_Poll()` 收到 `HAND_STEP_SKIPPED` 後，讓 PD11 保持亮起並返回。接下來只要 `recoveryPending` 仍為 true，空檔就用來觀察匯流排。CAN RX 中斷仍可把幀放入佇列，前景暫緩解碼、產生回報與一般 TX，仍會檢查致命故障。成功恢復後，等下一次沒有控制工作的輪詢再處理積存的幀。

**為何下一拍還要再取樣？** [Board_SampleBusQuiet()](Core/Src/main.c#L287) 先確認 UART 與 DMA 已空閒，再檢查殘留資料、接收錯誤和傳送完成旗標。若有未讀的 byte，就讀掉並回報不安靜。`Hand_MonitorDxlRecovery()` 清除 `quietObserved` 並將 `quietUs` 歸零，下一次觀察到安靜才重設 `quietSinceUs`。TIM6 只通知下一拍到了，無法保證最後一次輪詢之後沒有遲到的資料。

**如何確認復原到哪一步？** [Board_Init()](Core/Src/main.c#L172) 採 `DXL_RECOVERY_MANUAL`。底層 `recoveryRequired` 表示需要復原匯流排，整手的 `recoveryPending` 表示已決定略過、正在等待復原。`Hand_TryRecoverDxlBus()` 成功只表示可以重新讀取。

取得新回授後，平常用 `Hand_ApplyFeedback()`，復原輪則用 `Hand_ApplyRecoveredFeedback()`。後者用實際 `sampleUs` 取代固定週期計算關節差分，再由 [Finger_ResyncJoint()](My_Finger/finger_runtime.c#L60) 重新同步觀測器。**整輪是否成功，要看 `status.state` 是否回到 `RUNNING`。**

### hand_policy 如何影響復原

[hand_policy.h](My_Hand/hand_policy.h#L7) 有八個可由編譯選項覆寫的 `#define`。下表採用未覆寫的預設值。修改時須用相同設定重建整個目標，尤其 `HAND_DXL_MAX_WINDOW_ERRORS` 會改變 `dxlComm.window[]` 的長度。這些數值是軟體門檻，機構與通訊時序仍需[上板驗證](tests/XM430_faults.md)。

#### 哪些錯誤可以略過

| 參數                     | 預設值      | 哪裡判斷、改變後有何影響                                                                                                                                                                                             |
| ------------------------ | ----------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `HAND_DXL_ALLOW_TIMEOUT` | `0`         | [Hand_OnReadError()](My_Hand/hand_fault.c#L194) 只讓 CRC 進入容錯判斷。設 `1` 才把 `DXL_ERR_RX_TIMEOUT` 也列為候選。Header、Length、UART 錯誤和硬體 Alert 仍須停機。                                                 |
| `HAND_DXL_MODE_MASK`     | `7`         | [Hand_ModesAllowed()](My_Hand/hand_fault.c#L99) 檢查所有手指當下生效的 `control_mode`。任一指模式無效或未開放都不通過。上一輪成功寫入、當輪讀取失敗和下一輪復原前都會檢查。                                          |
| `HAND_DXL_MAX_HOLD_MA`   | `500.0f` mA | [Hand_Step()](My_Hand/hand_control.c#L129) 用上一輪量化前的九軸命令計算 `previousPeakMa`。全部絕對值都 ≤ 500 mA 且模式允許，`previousAllowed` 才是 true。超過只會取消下次略過的資格，馬達的 Current Limit 另行檢查。 |

每指用 `1u << control_mode` 取得對應位元，和遮罩做位元 AND。Idle、位置、力控制的模式值依序為 0、1、2，對應位元值 **1、2、4**。`HAND_DXL_MODE_MASK = 0` 關閉讀取容錯，`1` 只允許 Idle，`3` 允許 Idle 和位置，`7` 三種都允許。例如設為 3 時，只要食指在力控，整手就不能略過 CRC。此設定不限制正常運轉可選用的控制模式。

**參數允許後還要檢查什麼？** [Hand_OnReadError()](My_Hand/hand_fault.c#L188) 會先排除已鎖定的故障、中斷回報的異常及下一拍已到的情況。接著才一起檢查參數與以下條件。

- 已完成啟用後回授（[`controlReady`](#controlready-到底保證了什麼)），有合格的上一輪輸出（`previousAllowed`），且已綁定 `sampleQuiet`。
- CRC 必須早於正常讀取截止時間。Fast 群讀的 `readDiag.rxBytes` 還必須等於 `minRxBytes`，避免略過長度異常的回覆。
- DMA 已成功停收（`readDiag.rxStopResult == DXL_OK`），沒有 UART 錯誤，底層 Bus 已標記 `recoveryRequired`。

例如單純 CRC 未通過資格檢查，會經 `Hand_Fail()` 鎖定 `0x0206`，不會等到次數超限。若先遇到漏拍或其他故障，以先鎖定的來源為準。

#### 可以略過幾次

[Hand_OnReadError()](My_Hand/hand_fault.c#L168) 每次群組讀取失敗先記一筆，通過資格檢查後才依序比較連續次數、窗口次數、時效。次數用「大於」判斷，達到上限時仍要檢查其他條件。

| 參數                              | 預設值    | 哪裡判斷、改變後有何影響                                                                                                                       |
| --------------------------------- | --------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| `HAND_DXL_MAX_CONSECUTIVE_ERRORS` | `2`       | `consecutiveErrors > 2` 才報 `0x0201`。改成 `1` 時，連續第二次就停。只有完整控制成功才歸零，匯流排復原成功不會歸零。                           |
| `HAND_DXL_WINDOW_MS`              | `1000` ms | [expire_errors()](My_Hand/hand_fault.c#L111) 在記錄成功或失敗的回授時淘汰舊紀錄。距今恰好 1000 ms 就移除。延長窗口會讓較早的錯誤繼續列入統計。 |
| `HAND_DXL_MAX_WINDOW_ERRORS`      | `4`       | 窗口內第五筆失敗報 `0x0202`，即使中間每次都復原成功也會累計。若同時超過連續次數上限，先報 `0x0201`。                                           |

#### 最多能等多久

| 參數                    | 預設值    | 哪裡判斷、改變後有何影響                                                                                                                                                                                              |
| ----------------------- | --------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `HAND_DXL_QUIET_US`     | `300` µs  | [Hand_TryRecoverDxlBus()](My_Hand/hand_fault.c#L149) 要求 `quietObserved` 且 `quietUs >= 300`。設得越長，下一拍前越難滿足。最後取樣不足、模式已不允許或 `DXL_RecoverBus()` 失敗都報 `0x0204`，不會在這裡再等 300 µs。 |
| `HAND_DXL_MAX_STALE_US` | `4300` µs | [stale()](My_Hand/hand_fault.c#L120) 分別從 `lastValidFeedbackUs` 和 `lastOutputUs` 起算。任一間隔達 4300 µs 就報 `0x0203`。縮短這個值也會壓縮下一輪完成讀寫的時間。                                                  |

**安靜時間是最短等待條件，時效是最長容許間隔。** 遲到的資料會讓安靜時間重新起算，卻不會延長舊回授或舊命令的有效時間。`stale()` 在決定略過、等待復原、接受復原後的新回授時都可能觸發。4300 µs 從最後成功的讀取或寫入分別計算，不能從 CRC 發生時重新算，也不保證到時已切斷電流。

[復原輪的時限](My_Hand/hand_control.c#L76) 還要和正常週期取較早的截止點。新回授須趕在回授過期前完成，電流寫入須趕在舊輸出過期前完成。若輸出期限縮短，還要預留 `HAND_WRITE_US`（180 µs）。

`stale()` 直接判定過舊會報 `0x0203`，但若先在 `on_time()` 判定控制階段逾期，則報 `0x0401`。若在 `DXL_RecoverBus()` 內逾期，則報 `0x0204`、細碼 20。

**為什麼允許連續兩次，實際卻可能等不到第三次？** 每輪 1700 µs，假設每輪在相同時點完成讀寫，略過一輪的更新間隔約 3400 µs，略過兩輪約 5100 µs。後者已超過 4300 µs。只提高容許次數不會放寬時限。見[連續錯誤與過期案例](#同樣的-crc-為何得到不同錯誤碼)。

接著可查 [dxlComm 各欄位](#dxl-回授錯誤與復原紀錄)，或直接看[一次 CRC 後恢復控制](#一次-crc-後恢復控制)。

## 停機與 CAN 診斷

**先記錄原因，再由 App 執行停機，最後才嘗試通知上位機。** 這條路徑一旦成立，即使後來通訊恢復，韌體也不會自動回到 `RUNNING`。排除原因後須人工 Reset。

### 故障如何傳到整手

底層回報錯誤後，由呼叫端決定只記警告、略過本輪，或鎖定致命故障。前景統一用 [latch()](My_Hand/hand_fault.c#L71) 記錄整手致命故障並且將 `status.state` 改成 `STOPPING`。單純警告、獲准略過的讀取錯誤和直接進入 `Error_Handler()` 的初始化失敗，都不會觸發 `latch()`。

| 事件從哪裡來               | 哪一層決定如何處理                                               | 致命時如何記錄                            |
| -------------------------- | ---------------------------------------------------------------- | ----------------------------------------- |
| 馬達啟動檢查或正常寫入失敗 | [hand_xm430.c](My_Hand/hand_xm430.c) 或 `Hand_Step()` 檢查回傳值 | `Hand_Fail() → latch()`                   |
| 運轉中讀取回授失敗         | `Hand_OnReadError()` 決定是否可略過，復原期間另查時限            | `Hand_Fail() → latch()`，或直接 `latch()` |
| 單指控制回傳非 `FINGER_OK` | `Hand_Compute()` 保留失敗的手指索引及原因                        | `Hand_FailFingerControl() → latch()`      |
| PA0 外部急停 | 前景透過 `buttonPressed` 檢查已啟用的急停請求 | `Hand_Fail() → latch()` |
| CAN RX 或 UART 錯誤中斷    | 中斷記錄旗標，`Hand_CheckAndLatchFaults()` 在前景讀取            | `Hand_Fail() → latch()`                   |
| 排程、CAN 或計時器檢查失敗 | `Hand_Step()`、`on_time()`、`App_Init()` 或 `App_Poll()`         | `Hand_Fail() → latch()`                   |

### 哪些欄位一起更新

| 問題                                             | 實作上的關係                                                                                                                                                                              |
| ------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `status.errorCode` 和 `fault` 有何關聯？         | 兩者描述同一筆首次致命故障。`HandFaultRecord` 保留來源、底層結果與診斷，`HandStatus.errorCode` 提供[上位機可判讀的分類](#故障來源與錯誤碼)。`status` 還會隨流程更新狀態、警告和停機旗標。 |
| `HandStopRecord` 跟 `HandFaultRecord` 為何分開？ | `fault` 解釋為何要停，`stop` 記錄事後的命令和讀回結果。停機也會使用 DXL、改寫庫內最近一次診斷，因此鎖定當下必須先複製 `fault.dxlDiag`。                                                   |
| 「第一筆」如何決定？                             | `latch()` 只在來源有效且 `fault.source == HAND_FAULT_NONE` 時接受。先被前景鎖定者保留，可能與硬體事件的先後不同。後續拒絕覆寫原因，Alert 的硬體狀態則可在停機期間補查。                   |

### 為何保留 pendingIrqFault

`pendingIrqFault` 和 `fault.source` 共用 `HandFaultSource` 型別，寫入者和有效時機不同。

- **中斷記錄待處理事件。** [CAN RX callback](Core/Src/main.c#L350) 遇到 FIFO 溢位、取幀失敗或軟體 RX 佇列放不下時，經 `App_OnCanRxFault(detail)` 先在 `app_can.health.faultDetail` 記錄[接收故障明細](#can-通訊狀態與故障明細)，再將 `pendingIrqFault` 設為 `HAND_FAULT_CAN_RX`，並停用 RX 通知。UART 中斷走另一條路，經 `DXL_OnUartError()` 累積到 `bus->uartError`。
- **前景正式鎖定。** [Hand_CheckAndLatchFaults()](My_Hand/hand_fault.c#L230) 依序檢查 PA0、`pendingIrqFault` 和 DXL 的 `uartError`，最後回傳 `fault.source != HAND_FAULT_NONE`。即使沒有新中斷，先前已鎖定的 Finger 或 DXL 故障也會讓它回傳 `true`。
- **分開的原因。** 若中斷直接先寫 `fault.source`，`latch()` 會認為已有故障而拒絕補齊 `errorCode`、`dxlDiag` 和 `STOPPING`。`pendingIrqFault` 宣告為 `volatile`，供前景讀取中斷更新的值。正式故障紀錄由前景統一寫入。目前 `pendingIrqFault` 是單一旗標，輪詢後不清除，沒有事件佇列或計數功能。

例如運算中發生 CAN RX 佇列溢位，運算後的檢查就能阻止下一筆正常寫入。`Hand_CheckAndLatchFaults()` 也用於啟動時逐顆操作前、控制各階段、通訊復原和 CAN 收發之間。它不等待、不發停機封包，也無法代替每筆交易的回傳值檢查。

### 誰在故障後呼叫停機

**由 `App_Init()` 或 `App_Poll()` 呼叫 [halt_on_fault()](My_App/app.c#L231) 執行停機。** [latch()](My_Hand/hand_fault.c#L71) 記錄首次致命故障並把 `status.state` 設為 `STOPPING`，隨即返回呼叫端。實際呼叫與回傳順序見[寫入電流超限案例](#寫入電流超限)。

| App 當時在執行什麼                                | 進入停機的條件                                                                                                                                                                                                           |
| ------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [App_Init() 初始化](My_App/app.c#L52)             | `Hand_Attach()`、`Hand_Prepare()`、`Hand_Enable()` 或 `Hand_ReadInitialFeedback()` 回傳 `false`。若是板端 CAN 或排程計時器啟動失敗，App 先呼叫 `Hand_Fail()`，再呼叫 `halt_on_fault()`。                                 |
| [App_Poll() 一般輪詢開頭](My_App/app.c#L150)      | 先用 `Board_CanBusOff()` 檢查 Bus-off（`0x0503`），再用 `Board_CanRxOverrun()` 檢查 RX FIFO 溢位（`0x0501`）。任一成立就呼叫 `Hand_Fail()`。接著 `Hand_CheckAndLatchFaults()` 回傳 `true` 就停機。                       |
| [App_Poll() 控制週期到期](My_App/app.c#L163)      | `Hand_Step()` 回傳 `HAND_STEP_FATAL` 就停機。若回傳 `HAND_STEP_SKIPPED`，整手維持在 `DEGRADED`，PD11 持續亮到恢復正常控制或轉入四燈閃爍。                                                                                                              |
| [App_Poll() 等待通訊復原](My_App/app.c#L178)      | `Hand_IsControlDue()` 回傳 `false` 且 `dxlComm.recoveryPending == true` 時，呼叫一次 `Hand_MonitorDxlRecovery()`。隨後再查 `Hand_CheckAndLatchFaults()`，回傳 `true` 就在本次輪詢停機。否則直接返回，暫緩一般 CAN 收發。 |
| [App_Poll() 一般 CAN 收發結尾](My_App/app.c#L205) | `Board_Send()` 提交失敗，或 TX 佇列仍有待送幀且連續 100 ms 未成功提交，會由 `fail_can_tx()` 鎖定 `0x0502`。最後一次 `Hand_CheckAndLatchFaults()` 回傳 `true` 就停機。單次 TX 入列失敗只記警告。                          |

**一般輪詢如何判斷該停機？** 若已是 [`HALTED`](My_App/app.c#L146)，`App_Poll()` 先更新停機燈號，再執行 `service_halted_can()`，不會重複停機。其餘狀態下，[Hand_CheckAndLatchFaults()](My_Hand/hand_fault.c#L230) 依序檢查 PA0（`0x0601`）、`pendingIrqFault`（CAN RX，`0x0501`）和 DXL 的 `uartError`（`0x0206`）。只要 `fault.source != HAND_FAULT_NONE` 就回傳 `true`，包括先前已鎖定的故障。若在 [CAN 回報迴圈](My_App/app.c#L194) 查到故障，會在本次輪詢呼叫 `halt_on_fault()`。

#### Hand_MonitorDxlRecovery() 觀察什麼，何時會停機？

讀取失敗但允許略過時，[Hand_OnReadError()](My_Hand/hand_fault.c#L208) 設定 `recoveryPending = true`、切換到 `DEGRADED`，並立即觀察一次。等待下一拍期間，`App_Poll()` 每次進入復原分支，都會呼叫 [Hand_MonitorDxlRecovery()](My_Hand/hand_fault.c#L131) 執行以下檢查。

1. **先查故障。** 若已無待復原工作，或 `Hand_CheckAndLatchFaults()` 已查到致命故障，直接返回。
2. **取樣一次匯流排。** 透過 `sampleQuiet` 呼叫 [Board_SampleBusQuiet()](Core/Src/main.c#L287)。若取樣結果為不安靜（例如 UART 或 DMA 仍忙、有遲到的資料），就把 `quietObserved` 設為 `false`、`quietUs` 歸零。首次觀察到安靜時記下 `quietSinceUs`，後續以 `quietUs = now - quietSinceUs` 計算連續安靜時間。這一步不會等待，也不會呼叫 `DXL_RecoverBus()`。
3. **檢查回授與輸出是否過舊。** 無論匯流排是否安靜，[stale()](My_Hand/hand_fault.c#L120) 都會計算距離上次有效回授（`lastValidFeedbackUs`）和上次成功輸出（`lastOutputUs`）各過了多久。任一間隔 **達到 4300 µs**（`HAND_DXL_MAX_STALE_US` 預設值），就鎖定 `0x0203`。重新計算安靜時間不會延長這個期限。

**為何觀察後還要再查一次？** `Hand_MonitorDxlRecovery()` 回傳型別是 `void`。即使取樣前沒有故障，`stale()` 也可能在這次觀察中鎖定 `0x0203`。因此 [App_Poll()](My_App/app.c#L180) 隨即再呼叫 `Hand_CheckAndLatchFaults()`，確認有故障就呼叫 `halt_on_fault()`，無須等下一拍。可對照[等待期間過期的測試](tests/test_app.c#L430)。

等待期間 `quietUs` 未滿 **300 µs**（`HAND_DXL_QUIET_US` 預設值）本身不會觸發停機。到了下一拍，[Hand_TryRecoverDxlBus()](My_Hand/hand_fault.c#L149) 會再觀察一次。若未鎖定其他故障，但安靜時間仍不足、控制模式不允許復原，或 `DXL_RecoverBus()` 失敗，才鎖定 `0x0204`，由 [Hand_Step()](My_Hand/hand_control.c#L89) 回傳 `HAND_STEP_FATAL`，再由 `App_Poll()` 呼叫 `halt_on_fault()`。

### 停機流程與確認結果

[halt_on_fault()](My_App/app.c#L231) 在前景依序完成三件事。

1. **停止正常排程。** [Board_StopIO()](Core/Src/main.c#L278) 停用 TIM6、TIM7 排程中斷與一般 CAN 接收通知，取消待送 Mailbox，保留 DXL 計時與 UART、DMA 中斷。如果先鎖定的故障與 CAN RX／TX 無關，清掉同時到達的 CAN 接收故障明細。
2. **嘗試停機並記錄確認結果。** [Hand_StopOnFault()](My_Hand/hand_fault.c#L251) 呼叫 [Hand_TryStopMotors()](My_Hand/hand_xm430.c#L286)，依下表更新 `stop`，再由 [stop_flags()](My_Hand/hand_fault.c#L242) 彙整 `status.stopFlags`。最後將 `status.state` 設為 `HALTED`。返回後，App 隨即呼叫 [Board_StartHaltedLeds()](My_App/app.c#L240) 先點亮四燈並開始計時。即使一顆馬達都沒有回覆也會走到這裡。
3. **準備診斷 CAN。** 若 `app_can.health.started` 為 false，嘗試 [Board_StartDiagnosticCAN()](Core/Src/main.c#L235)。啟動失敗就呼叫 `Board_Fatal()`，[進入 Error_Handler](#進入-error_handler)。若 CAN 已啟動，設定 `app_can.health.faultEventPending = true` 並立即執行一次 `service_halted_can()`。返回主迴圈後，[App_Poll()](My_App/app.c#L144) 看到 `HALTED` 就先更新停機燈號，再執行 `service_halted_can()`。

**第 2 步如何選擇停機方式？**

| [Hand_TryStopMotors()](My_Hand/hand_xm430.c#L286) 當下的條件                                                                             | 接著做什麼                                                                                                                                                                          |
| ---------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 尚無故障、已嘗試過，或群組未建滿九軸                                                                                                     | 直接返回。其餘情況先設 `stop.attempted`。                                                                                                                                           |
| Bus 要求復原或有 UART 錯誤                                                                                                               | [bus_ready()](My_Hand/hand_xm430.c#L224) 呼叫 [Board_BusQuiet()](Core/Src/main.c#L305)，單次最多等 15 ms，連續安靜 6 ms 才嘗試 `DXL_RecoverBus()`。復原失敗就可能無法送出停機命令。 |
| `controlReady`、`torqueOnMask == HAND_ALL_AXES`，原故障及診斷均無 Alert，且 `fault.dxlResult` 非 `DXL_ERR_DEVICE`、`DXL_ERR_UNSUPPORTED` | [try_zero_current()](My_Hand/hand_xm430.c#L261) 群寫 0 mA，逐軸讀回 Goal Current。非零則補寫該軸並再讀。九軸均確認就返回，扭矩可維持啟用。                                          |
| 不符合先寫零電流的條件，或零電流未完整確認                                                                                               | 嘗試關扭矩。只有先試零電流又失敗才設 `fallbackUsed`，並在轉向關扭矩前再次檢查 Bus。                                                                                                 |
| 進入關扭矩流程                                                                                                                           | 群寫 Torque Enable = false。若不支援則再辨識可操作的 XM430 子群。逐軸讀回，必要時嘗試單顆關閉並再讀。最後對有 Alert 的軸補查 `fault.hardwareStatus[]`。                             |

運轉中使用 `Board_SampleBusQuiet()` 逐次取樣，停機時才使用 `Board_BusQuiet()` 等待。`HAND_DXL_QUIET_US` 不會改變這裡的 6 ms。如何區分「已送出」與「已讀回」見 [HandStopRecord 與 stopFlags](#handstoprecord-如何轉成-stopflags)。

### service_halted_can 在停機後做什麼

**`service_halted_can()` 讓上位機在機器手已停機時，仍能透過 CAN 查到故障原因與停機結果。** 每次只處理一輪就返回。即使上位機錯過第一次通知，仍可稍後送 Ping 查詢。

| 函式                                                    | 使用時機                   | 處理的問題                                                                          |
| ------------------------------------------------------- | -------------------------- | ----------------------------------------------------------------------------------- |
| [Hand_CheckAndLatchFaults()](My_Hand/hand_fault.c#L230) | 初始化、控制與通訊復原期間 | 有沒有故障需要中止正常工作？檢查中斷旗標、UART 錯誤及已鎖定的故障。                 |
| [service_halted_can()](My_App/app.c#L34)                | `HALTED`，停機處置已結束   | 如何把已記錄的 `hand_control.status` 送給上位機？不再讀寫馬達、重做停機或解除故障。 |

每次呼叫依序執行以下三步。

1. **檢查 CAN。** 若 CAN 尚未啟動或正在 Bus-off，立即返回，保留尚未送出的事件。
2. **主動通知一次（ID 100）。** `app_can.health.faultEventPending` 為 true 且有空的傳送 Mailbox 時，先清除此旗標，再呼叫 `Board_Send()`。沒有空位就留到下一輪。若已呼叫 `Board_Send()` 卻失敗，程式不會自動重送這筆事件。
3. **回覆查詢（ID 0 → ID 101）。** [Board_ReadDiagnostic()](Core/Src/main.c#L250) 每輪直接從 CAN FIFO0 最多取一幀。只有標準資料幀、ID 0、DLC 為 0 或 8，且有空的傳送 Mailbox，才嘗試回覆 ID 101。已取出的 Ping 若無法回覆，不會留到下輪，上位機可再次查詢。

停機時停用了一般 CAN 接收中斷通知，診斷改由前景直接讀取硬體 FIFO，不經一般 RX、TX 軟體佇列。模式切換、軌跡、力控及清警告等指令即使被讀到也不執行。

例如上位機在停機後才連線，可以送出 **ID 0、DLC 0**。收到的 ID 101 與原本 ID 100 使用[相同的 8 bytes 狀態格式](#can-封包判讀)。回覆中的 `HALTED` 表示韌體已停止正常控制，還要看 `stopFlags` 才知道哪些停機動作已確認。可對照[傳送暫時無空位](tests/test_app.c#L247)及[事件送出失敗後重複 Ping](tests/test_app.c#L484)的測試。

## 進入 Error_Handler

[Error_Handler()](Core/Src/main.c#L421) 直接執行 `__disable_irq()`，自行啟用 GPIOD 時鐘，將 PD11～PD14 設為高電位輸出並保持恆亮，再進入 `while (1)`。即使尚未執行 `MX_GPIO_Init()`，這條路徑也不依賴 SysTick 或延遲函式。它不返回主迴圈，不讀寫馬達，也不執行 `service_halted_can()`。這是 MCU 正在執行的程式位置，`HandRunState` 沒有對應的第六個狀態。

| 如何進入         | 進入前發生了什麼                                                                                                                                                   | RAM 裡還能查到什麼                                                                                                      |
| ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------- |
| **直接進入**     | [系統時鐘](Core/Src/main.c#L145)、[CAN 周邊](Core/Src/can.c#L52)、[UART](Core/Src/usart.c#L51) 等初始化失敗，或 [Board_Init()](Core/Src/main.c#L172) 無法啟動 TIM2 | 這些路徑沒有呼叫 `halt_on_fault()`。`state` 可能仍是 `INITIALIZING`，`errorCode` 可能仍為 0。不能據此認定已經停機。     |
| **先停機再進入** | [halt_on_fault()](My_App/app.c#L238) 已完成 `Hand_StopOnFault()`，但無法啟動診斷 CAN，經 [Board_Fatal()](Core/Src/main.c#L344) 進入                                | `state` 已是 `HALTED`，保留原本的 `fault`、`stop` 和 `status`。診斷 CAN 啟動失敗不會再覆寫首次故障，也不會送出 ID 100。 |

**如何定位？** 在 `Error_Handler()` 設中斷點，查看呼叫堆疊，先辨認是初始化函式還是 `Board_Fatal()` 呼叫它。若程式停在 [HardFault_Handler()](Core/Src/stm32f4xx_it.c#L89) 等例外處理函式，這些函式有自己的迴圈，也不會自動產生整手故障碼。

## 變數與狀態碼速查

若想先看執行順序，可直接去[逐步案例](#逐步案例)。除錯時，依手邊的資料選一個入口。

| 手邊的資料   | 優先查閱                                                                                                                                                                   |
| ------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Keil Watch   | [整手狀態](#整手狀態與啟動) · [啟動與 `controlReady`](#controlready-到底保證了什麼) · [HandControlContext](#handcontrolcontext-欄位速查) · [排程與回傳值](#時間與單輪結果) |
| 讀取曾經失敗 | [dxlComm](#dxl-回授錯誤與復原紀錄) · [DXL 詳細碼](#dxl-診斷與詳細碼) · [交易紀錄](#如何挑選-dxl_diag)                                                                      |
| 首次致命故障 | [來源與錯誤碼](#故障來源與錯誤碼) · [特殊分類](#會改變對外分類的條件) · [Finger 回傳值](#finger-的回傳值)                                                                  |
| 上位機回覆   | [CAN 封包](#can-封包判讀) · [警告位元](#整手與關節警告) · [停機確認](#handstoprecord-如何轉成-stopflags)                                                                   |
| CAN 本身異常 | [app_can.health 與明細值](#can-通訊狀態與故障明細) · [停機後的診斷輪詢](#service_halted_can-在停機後做什麼)                                                                |

### controlReady 到底保證了什麼

[啟動順序](My_App/app.c#L52) 中有兩次 `Hand_ReadInitialFeedback()`。第一次在設定完成後，第二次在扭矩啟用後。只有後者能讓 `controlReady` 成為 true。

| 時點                                         | `torqueOnMask`                    | `controlReady` | `status.state` |
| -------------------------------------------- | --------------------------------- | -------------- | -------------- |
| `Hand_Prepare()` 結尾首次取得設定後回授      | 0                                 | false          | INITIALIZING   |
| `Hand_Enable()` 逐顆寫入並讀回 Torque Enable | 每確認一軸設一位，完成時 `0x01FF` | false          | INITIALIZING   |
| 等待 100 ms，第二次取得有效回授且無故障      | `0x01FF`                          | true           | INITIALIZING   |
| CAN 和計時器啟動成功                         | `0x01FF`                          | true           | RUNNING        |
| 之後若故障停機，即使已讀回全部 Torque Off    | 仍為 `0x01FF`                     | 仍為 true      | HALTED         |

[Hand_ReadInitialFeedback()](My_Hand/hand_xm430.c#L203) 設定 `controlReady` 時也記下 `dxlComm.lastValidFeedbackUs`。它代表系統曾完成上述啟動條件，供**讀取容錯資格**及**停機時能否先寫零電流**使用。第一輪正常寫入前 `dxlComm.previousAllowed` 仍為 false，尚不能略過讀取失敗。`torqueOnMask` 只累積啟用時的確認，停機另記 `stop.torqueOffMask`。判斷現在能否正常控制，先看 `status.state` 以及 `Hand_CheckAndLatchFaults()` 的結果。

### HandControlContext 欄位速查

[結構定義](My_Hand/hand_control.h#L34) 將一份整手控制資料分成下列用途。展開 `hand_control` 時，先依問題選定欄位，再看相應明細。

| 欄位                           | 內容與更新時機                                                                                                                                                                                                 |
| ------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `model`                        | 指向手型，`axes[i]` 將群組索引對到馬達 ID、手指及關節，`fingers[]` 保存各指控制狀態。                                                                                                                          |
| `bus`、`group`                 | 板端 DXL Bus 及 `Hand_Attach()` 建立的馬達群組。`DXL_GetBusState()` 可查 `stopping`（底層收發停止處理中）、`recoveryRequired`（下一筆交易前需復原）、`uartError`。                                             |
| `buttonPressed` | App 綁定的 `Board_ButtonStopRequested()`。兩種組態都讀取 PA0，僅啟用時回報停機請求。 |
| `readMode`、`sampleQuiet`      | `Hand_Prepare()` 選定 `DXL_SYNC_READ` (1) 或 `DXL_FAST_SYNC_READ` (2)。`sampleQuiet` 指向不等待的 `Board_SampleBusQuiet()`，供運轉中觀察匯流排。                                                               |
| `startupMotorId`               | 逐顆檢查、設定及啟用時填入當前 ID，失敗時可能保留。整組操作通常為 0。ID 與陣列索引不同。                                                                                                                       |
| `torqueOnMask`、`controlReady` | 啟用確認遮罩與啟用後回授就緒紀錄，見[啟動順序](#controlready-到底保證了什麼)。                                                                                                                                 |
| `timing`                       | TIM6 排程、階段耗時、漏拍與完整週期數，見下表。                                                                                                                                                                |
| `feedback`                     | 最近一次成功讀完整組的九軸原始值與換算值。讀取失敗時保留舊值，檢查 `dxlComm.lastValidFeedbackUs` 判斷時效。                                                                                                    |
| `readDiag`、`writeDiag`        | 初始讀取會填 `readDiag`。正常控制每次接下新週期先清空兩者，再各自於讀寫後複製 DXL 診斷。未執行的階段也會看到 0。                                                                                               |
| `dxlComm`                      | [HandDxlCommHealth](My_Hand/hand_fault.h#L53) 記錄 DXL 回授讀取錯誤、最近有效回授、上次輸出、安靜時間與復原進度。                                                                                              |
| `pendingIrqFault`              | 中斷交給前景的待處理來源。目前正常值 `HAND_FAULT_NONE`，CAN 接收異常時為 `HAND_FAULT_CAN_RX`。                                                                                                                 |
| `fault`                        | `HandFaultRecord` 保存首筆致命原因、單指或 DXL 細節，必要時補查硬體 Alert。                                                                                                                                    |
| `stop`                         | `HandStopRecord` 保存停機嘗試、送出與逐軸確認。                                                                                                                                                                |
| `status`                       | `HandStatus` 對外摘要。`state` 表示運行階段，`errorCode` 表示致命分類，`dxlDetail` 表示底層結果，`warningFlags` 記錄整手累積事件與未清除的關節警告摘要，`stopFlags` 摘要停機結果。後兩者都可同時設多個位元。 |

#### 時間與單輪結果

[Hand_Tick() 與 Hand_Step()](My_Hand/hand_control.c#L26) 使用微秒時間。正常週期 **1700 µs**，從 `scheduledUs` 算起，讀取須在 **850 µs** 前完成、運算在 **1450 µs** 前完成、寫入在 **1630 µs** 前完成，保留 70 µs。復原輪可能依回授及輸出剩餘時限再縮短。達到截止時間即逾期。

| `timing` 欄位                                  | 判讀方式                                                                                                                             |
| ---------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| `sequence`、`scheduledUs`                      | TIM6 發布的排程序號與預定時間。若多個週期合併，序號可一次增加多個。                                                                  |
| `consumed`、`missed`、`completed`              | 前景已接手的序號、漏掉的週期總數、完整成功次數。`sequence != consumed` 表示有工作，差值大於 1 會記漏拍並鎖定故障。略過也會消耗序號。 |
| `latenessUs`、`readUs`、`computeUs`、`writeUs` | 開始時相對排程的延遲，以及各階段耗時。新週期先將三段耗時清零，提早退出時後段可能未執行。                                             |
| `elapsedUs`、`maxElapsedUs`                    | 本輪最近一次記錄時相對排程的耗時。最大值在走到寫入後才更新，早退不一定列入。                                                         |

`HandStepResult` 是單次函式回傳值，與整手的 `status.state` 分開解讀。

|  值 | `Hand_Step()` 回傳  | 後續動作                                           |
| --: | ------------------- | -------------------------------------------------- |
|   0 | `HAND_STEP_IDLE`    | 無到期工作。App 通常先檢查 `Hand_IsControlDue()`。 |
|   1 | `HAND_STEP_OK`      | 完成讀取、運算、寫入與檢查，更新輸出紀錄。         |
|   2 | `HAND_STEP_SKIPPED` | 可容忍的讀取失敗，本輪不算、不寫，進入復原觀察。   |
|   3 | `HAND_STEP_FATAL`   | 致命故障已鎖定，交給 App 停機。                    |

### DXL 回授錯誤與復原紀錄

`hand_control.dxlComm` 只追蹤馬達回授與復原。CAN 收發異常不會增加 `dxlComm.totalReadErrors` 或設定 `dxlComm.recoveryPending`。CAN 告警請查 `status.warningFlags`，致命故障請查 `fault.source` 與 `status.errorCode`。

| `dxlComm` 欄位                                                     | 更新時機與意義                                                                                                              |
| ------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------- |
| `totalReadErrors`、`crcErrors`、`timeoutErrors`、`frameErrors`     | 控制讀取失敗總數，以及 CRC、RX Timeout、Header 或 Length 三類計數。其他錯誤也計入總數。                                     |
| `lastErrorDiag`、`lastErrorUs`                                     | 最近一次控制讀取失敗的診斷與完成時間，成功後仍保留。                                                                        |
| `consecutiveErrors`、`windowErrors`                                | 尚未完成一整輪成功控制的連續失敗數、滑動窗口內失敗數。成功只歸零前者。                                                      |
| `window[]`、`oldest`                                               | 錯誤時間戳環形陣列及最舊有效項索引。讀取失敗與記錄有效回授時都會淘汰過期項目。                                              |
| `lastValidFeedbackUs`、`lastOutputUs`                              | 上次有效回授時間、上次正常電流寫入完成時間。兩者分別限制資料及舊命令可維持多久。                                            |
| `previousPeakMa`、`previousAllowed`                                | 完整成功後記錄最大絕對命令電流，以及當時模式和電流是否符合略過資格。                                                        |
| `recoveryPending`、`quietObserved`                                 | 前者表示正等待匯流排復原，後者表示已觀察到本段安靜的起點。匯流排復原成功就清除 `recoveryPending`，致命退出時可能仍為 true。 |
| `lastActivityUs`、`quietSinceUs`、`quietUs`                        | 最近一次不安靜的時刻、本段開始安靜的時刻、目前累計安靜長度。未安靜時 `quietUs` 歸零。                                       |
| `sampleUs`、`maxSampleUs`                                          | 相鄰有效回授完成時間差、已至少完成一輪後記錄的最大間隔。                                                                    |
| `recoveryCount`、`lastRecoverySampleUs`、`lastRecoveryOutputGapUs` | 成功恢復的完整輪數，以及最近一次復原輪的回授與輸出間隔。一次復原可涵蓋多次讀取失敗。                                        |

`Us` 欄位以微秒為單位。時間差採 32 位無號減法，計時器回捲時仍依差值判讀。

### 故障來源與錯誤碼

先看 [HandFaultRecord](My_Hand/hand_fault.h#L28) 的 `source` 判斷是哪個階段提交故障，再看 [HandStatus](My_Hand/hand_status.h) 的 `errorCode` 判斷對外分類。兩者沒有固定的一對一關係。以 `HAND_FAULT_WRITE` 為例，傳送逾時通常報 `0x0205`，命令電流超限報 `0x0302`，控制截止時間超限則報 `0x0401`。

#### 首次故障記錄

| `fault` 欄位                              | 要回答的問題                                                                                                                                 |
| ----------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `source`                                  | 哪個階段首先鎖定致命故障？`HAND_FAULT_NONE` 表示尚無。                                                                                       |
| `dxlResult`                               | 鎖定時提交的 `DXL_Result`。按鈕、CAN、計時器、單指故障可為 `DXL_OK`。排程逾期也可由上層指定 `DXL_ERR_DEADLINE`。                                   |
| `dxlDiag`                                 | 鎖定時庫內最近一筆 DXL 診斷，加上當時 Bus 的 UART 錯誤位元。`dxlDiag.result` 可能與 `dxlResult` 不同，例如運算逾時前最近的馬達交易仍然成功。 |
| `fingerResult`、`fingerIndex`             | 單指控制失敗才有效。`fingerResult != FINGER_OK` 時，索引 0、1、2 依序為拇指、食指、中指。不可從預設 0 推斷拇指出錯。                         |
| `hardwareStatusMask`、`hardwareStatus[i]` | 停扭矩嘗試後，對原先回報 Alert 的軸讀 Hardware Error Status。只有 bit i 為 1 才代表該軸讀取成功，未設位時陣列值 0 無法證明無故障。           |

#### 來源與一般對應

`HandFaultSource` 的數字依 [hand_fault.h](My_Hand/hand_fault.h#L9) 目前的 C 列舉順序，供除錯器辨認。CAN 傳的是右欄所列的 `HandErrorCode`。下表先列 [error_code()](My_Hand/hand_fault.c#L14) 的一般對應，特殊條件接在下表之後。

| 內部值 | `fault.source`           | `status.errorCode` 與名稱              | 常見觸發時機                                                                                                |
| -----: | ------------------------ | -------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
|      0 | `HAND_FAULT_NONE`        | `0x0000` `HAND_ERROR_NONE`             | 尚未鎖定致命故障。初始化中與可復原的 DEGRADED 也可以是 0。                                                  |
|      1 | `HAND_FAULT_INIT`        | `0x0101` `HAND_ERROR_SERVO_INIT`       | 建立 Bus、Device、Group 失敗，群組不符，Ping、型號或支援性檢查失敗，設定前的九軸試讀失敗。                  |
|      2 | `HAND_FAULT_CONFIG`      | `0x0102` `HAND_ERROR_SERVO_CONFIG`     | 啟動檢查回報 `DXL_ERR_DEVICE`，例如不允許的帶扭矩狀態，或設定工作模式、回傳延遲、零目標與驗證失敗。         |
|      3 | `HAND_FAULT_ENABLE`      | `0x0103` `HAND_ERROR_SERVO_ENABLE`     | 逐顆開啟 Torque Enable，寫入或讀回確認失敗。                                                                |
|      4 | `HAND_FAULT_SCHEDULE`    | `0x0401` `HAND_ERROR_CONTROL_DEADLINE` | 漏拍、開始時讀取時間已不足，或處理讀取失敗時下一拍已到。                                                    |
|      5 | `HAND_FAULT_READ`        | `0x0206` `HAND_ERROR_SERVO_READ`       | `Hand_ReadInitialFeedback()` 失敗、正常讀取不符合略過資格，或 `Hand_CheckAndLatchFaults()` 發現 UART 錯誤。 |
|      6 | `HAND_FAULT_COMPUTE`     | `0x0402` `HAND_ERROR_CONTROL_INVALID`  | 單指控制模式無效或力投影計算失敗。                                                                          |
|      7 | `HAND_FAULT_WRITE`       | `0x0205` `HAND_ERROR_SERVO_WRITE`      | 正常週期送出九軸目標電流失敗，直接鎖定，沒有讀取容錯。                                                      |
|      8 | `HAND_FAULT_CAN_RX`      | `0x0501` `HAND_ERROR_CAN_RX`           | CAN RX FIFO 溢位、取幀失敗、接收佇列已滿。                                                                  |
|      9 | `HAND_FAULT_CAN_TX`      | `0x0502` `HAND_ERROR_CAN_TX`           | `Board_Send()` 失敗，或有待送資料卻持續 100 ms 無法提交 Mailbox。                                           |
|     10 | `HAND_FAULT_CAN_START`   | `0x0504` `HAND_ERROR_CAN_START`        | 設定 CAN Filter、啟動 CAN 或啟用 RX 通知失敗。                                                              |
|     11 | `HAND_FAULT_CAN_BUS_OFF` | `0x0503` `HAND_ERROR_CAN_BUS_OFF`      | `App_Poll()` 檢查到 CAN Bus-off。                                                                           |
|     12 | `HAND_FAULT_TIMER`       | `0x0403` `HAND_ERROR_TIMER`            | `Board_StartTimers()` 失敗，包括 TIM6 週期不符或相關計時器啟動失敗。                                        |
|     13 | `HAND_FAULT_BUTTON`      | `0x0601` `HAND_ERROR_BUTTON`           | PA0 外部急停。沿用標準停機流程，放開按鈕後仍須人工 Reset。 |

#### 會改變對外分類的條件

| `status.errorCode` 與名稱              | 觸發條件                                                                        | `fault.source` 與結果                                                           |
| -------------------------------------- | ------------------------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| `0x0301` `HAND_ERROR_SERVO_ALERT`      | `Hand_Fail()` 收到 `DXL_ERR_HW_ALERT`                                           | 保留原來源，優先報硬體 Alert。查 `deviceError[]` 及 `hardwareStatusMask`。      |
| `0x0302` `HAND_ERROR_CURRENT_LIMIT`    | `Hand_Fail()` 收到 `DXL_ERR_LIMIT`                                              | 保留原來源，如 Current Limit 未知或命令超出可接受範圍。與 500 mA 容錯門檻無關。 |
| `0x0401` `HAND_ERROR_CONTROL_DEADLINE` | `Hand_Fail()` 收到 `DXL_ERR_DEADLINE` 且來源為 SCHEDULE、READ、COMPUTE 或 WRITE | `fault.source` 指出逾期的階段。INIT、CONFIG、ENABLE 的 Deadline 仍按各自類別。  |
| `0x0201` `HAND_ERROR_DXL_CONSECUTIVE`  | 符合略過資格，但連續失敗數超限                                                  | READ，保留本次讀取錯誤。                                                        |
| `0x0202` `HAND_ERROR_DXL_FREQUENT`     | 連續次數未超限，但滑動窗口內錯誤過多                                            | READ，保留本次讀取錯誤。                                                        |
| `0x0203` `HAND_ERROR_DXL_STALE`        | 決定略過、觀察復原或接受新回授時，回授或舊輸出已過期                            | READ，取 `dxlComm.lastErrorDiag.result`。因此主碼可表示過舊，細碼仍為 CRC。     |
| `0x0204` `HAND_ERROR_DXL_RECOVERY`     | 復原前安靜不足、模式不允許或 `DXL_RecoverBus()` 失敗                            | READ，條件不符為 `DXL_ERR_RECOVERY`，有呼叫復原則取其失敗結果。                 |

後四個通訊分類由 [hand_fault.c](My_Hand/hand_fault.c#L120) 直接呼叫 `latch()` 指定，會保留指定分類。例如復原函式回傳 `DXL_ERR_DEADLINE` 時，主碼是 `0x0204`，細碼為 20。

#### Finger 的回傳值

[FingerResult](My_Finger/finger_runtime.h#L13) 是單指控制函式的結果。三種正常模式為 `FINGER_IDLE = 0`、`FINGER_POS_CTRL = 1`、`FINGER_FORCE_CTRL = 2`，模式值與以下結果碼各自獨立。

|  值 | `fault.fingerResult`       | 觸發時機                                                                                                                                 |
| --: | -------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
|   0 | `FINGER_OK`                | 未記錄單指控制錯誤。其他來源仍可能造成整手停機。                                                                                         |
|   1 | `FINGER_INVALID_MODE`      | `Finger_UpdateControl()` 遇到無對應分支的 `control_mode`。                                                                               |
|   2 | `FINGER_PROJECTION_FAILED` | 力控的 [computeProjF_4x3_FR()](My_Finger/finger_control.c#L11) 失敗，例如關節數非 3、接觸分量非 3 ～ 6、行列式非正或非有限、倒數非有限。 |

後兩者都對應 `HAND_FAULT_COMPUTE` 和 `0x0402`。要區分是哪一指、哪一種錯誤，讀 `fault.fingerIndex` 及 `fault.fingerResult`。

### DXL 診斷與詳細碼

[detail_code()](My_Hand/hand_fault.c#L39) 將 `fault.dxlResult` 轉成穩定的 `status.dxlDetail`。下表列出全部映射，含底層解析中的中間結果。診斷時先看主碼，再用細碼縮小範圍。[CAN ID 100／101](#can-封包判讀) 的 B5 直接使用這個詳細碼。

|  值 | `HandDetailCode`                | `DXL_Result`            | 意義或出現時機                               |
| --: | ------------------------------- | ----------------------- | -------------------------------------------- |
|   0 | `HAND_DETAIL_NONE`              | `DXL_OK`                | 未附帶 DXL 失敗原因。仍須看整手主碼。        |
|   1 | `HAND_DETAIL_DXL_MORE`          | `DXL_MORE`              | 封包尚未收齊，解析器需要更多資料。           |
|   2 | `HAND_DETAIL_DXL_INVALID_PARAM` | `DXL_ERR_INVALID_PARAM` | 參數、物件、長度或群組配置不合法。           |
|   3 | `HAND_DETAIL_DXL_BUSY`          | `DXL_ERR_BUSY`          | Bus、資源或 HAL 正忙。                       |
|   4 | `HAND_DETAIL_DXL_TX_START`      | `DXL_ERR_TX_START`      | 傳送啟動失敗。                               |
|   5 | `HAND_DETAIL_DXL_TX_TIMEOUT`    | `DXL_ERR_TX_TIMEOUT`    | 已啟動傳送，等待完成逾時。                   |
|   6 | `HAND_DETAIL_DXL_RX_START`      | `DXL_ERR_RX_START`      | 接收 DMA 啟動失敗。                          |
|   7 | `HAND_DETAIL_DXL_RX_TIMEOUT`    | `DXL_ERR_RX_TIMEOUT`    | 等待有效回覆逾時。                           |
|   8 | `HAND_DETAIL_DXL_UART`          | `DXL_ERR_UART`          | UART 或其錯誤回呼回報異常，查 `uartError`。  |
|   9 | `HAND_DETAIL_DXL_DMA`           | `DXL_ERR_DMA`           | DMA 接收狀態或資料計數異常。                 |
|  10 | `HAND_DETAIL_DXL_DMA_STOP`      | `DXL_ERR_DMA_STOP`      | 停止或取消 DMA 未成功，另查 `rxStopResult`。 |
|  11 | `HAND_DETAIL_DXL_HEADER`        | `DXL_ERR_HEADER`        | 封包標頭錯誤。                               |
|  12 | `HAND_DETAIL_DXL_LENGTH`        | `DXL_ERR_LENGTH`        | 封包長度、資料寬度或接收量不符。             |
|  13 | `HAND_DETAIL_DXL_CRC`           | `DXL_ERR_CRC`           | CRC 驗證失敗。                               |
|  14 | `HAND_DETAIL_DXL_ID`            | `DXL_ERR_ID`            | ID 超出範圍或回覆 ID 不符。                  |
|  15 | `HAND_DETAIL_DXL_DUPLICATE_ID`  | `DXL_ERR_DUPLICATE_ID`  | 註冊、組群或回覆出現重複 ID。                |
|  16 | `HAND_DETAIL_DXL_BUFFER_FULL`   | `DXL_ERR_BUFFER_FULL`   | 裝置表或封包緩衝容量不足。                   |
|  17 | `HAND_DETAIL_DXL_INSTRUCTION`   | `DXL_ERR_INSTRUCTION`   | 回覆指令欄位不符預期。                       |
|  18 | `HAND_DETAIL_DXL_DEVICE`        | `DXL_ERR_DEVICE`        | 裝置回報錯誤，或上層發現設定、讀回值不符。   |
|  19 | `HAND_DETAIL_DXL_HW_ALERT`      | `DXL_ERR_HW_ALERT`      | 回覆含硬體 Alert，且該操作不允許 Alert。     |
|  20 | `HAND_DETAIL_DXL_DEADLINE`      | `DXL_ERR_DEADLINE`      | 截止時間已到或剩餘時間不足。                 |
|  21 | `HAND_DETAIL_DXL_RECOVERY`      | `DXL_ERR_RECOVERY`      | Bus 尚需復原，或復原條件不成立。             |
|  22 | `HAND_DETAIL_DXL_UNSUPPORTED`   | `DXL_ERR_UNSUPPORTED`   | 型號、韌體、功能或回覆設定不支援該操作。     |
|  23 | `HAND_DETAIL_DXL_LIMIT`         | `DXL_ERR_LIMIT`         | 限制值未知、非有限數值或數值超出範圍。       |
| 255 | `HAND_DETAIL_UNKNOWN`           | 未映射值                | `detail_code()` 找不到對應項。               |

#### 如何挑選 DXL_Diag

看本輪用 `readDiag` 或 `writeDiag`，追最後一次控制讀取失敗用 `dxlComm.lastErrorDiag`，追首次致命故障當下用 `fault.dxlDiag`。停機後直接讀取庫的 `DXL_GetLastDiag()` 可能只剩停機交易。

| 欄位                               | 意義                                                                                                                                                                                        |
| ---------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `result`、`mode`                   | 庫保存的交易結果和讀取模式。單顆讀取為 `DXL_READ` (0)，群組模式見 `readMode`。                                                                                                              |
| `expectedMask`、`receivedMask`     | 預期與已接受回覆的位置。Fast 群讀失敗會清除 `receivedMask`，不能據此推斷九顆都失聯。                                                                                                        |
| `deviceError[i]`                   | 狀態封包的 Error byte。低 7 位表示裝置錯誤，bit 7 為 Alert。單顆啟動交易看槽 0 並對照 `startupMotorId`，群組交易依成員順序。                                                                |
| `uartError`                        | [HAL UART 錯誤位元](Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_uart.h#L256) 可相加。`0x01` 同位、`0x02` 雜訊、`0x04` 幀格式、`0x08` 溢位、`0x10` DMA。與 `dxlDetail = 8` 屬於不同編碼。 |
| `txBytes`、`rxBytes`、`minRxBytes` | 傳送量、收到的位元組數、預期回覆長度下限。Fast CRC 是否可略過還會比較後兩者。                                                                                                               |
| `txUs`、`elapsedUs`                | 庫記錄的傳送階段及交易耗時，單位 µs。與整輪 `timing.elapsedUs` 的起點不同。                                                                                                                 |
| `rxStopResult`                     | 接收清理結果。即使主結果為 CRC，仍可能同時有停收失敗，因而禁止略過。                                                                                                                        |
| `consecutiveFailures`              | 庫追蹤群組讀取的連續失敗數，群讀成功即可清零。整手的 `dxlComm.consecutiveErrors` 要等完整控制輪成功才清零。                                                                                 |

### CAN 通訊狀態與故障明細

在 Watch 展開 [`app_can.health`](My_App/app_can_health.h)。先看 `hand_control.status.errorCode` 判斷整手停機原因，再看 `app_can.health.faultDetail` 區分同一錯誤碼下的原因。若只出現警告，可從兩個計數器判斷發生次數。

| `AppCanHealth` 欄位 | 意義與更新時機                                                                                                             |
| ------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| `started`           | 一般 CAN 或停機後的診斷 CAN 啟動成功。即使為 true，仍可能處於 Bus-off，需另查 `Board_CanBusOff()`。                        |
| `faultEventPending` | 停機後等待嘗試傳送 ID 100。Bus-off 或 Mailbox 暫滿時保留，呼叫 `Board_Send()` 前清除。清除不保證對方已收到。               |
| `txWaiting`         | 前景檢查時一般 TX 佇列仍有待送幀，開始或繼續計時。每次成功提交一幀就結束該段等待，若仍有待送幀則重新計時。                 |
| `txWaitStartUs`     | 該段等待的起點，單位 µs。只在 `txWaiting` 為 true 時有意義。停機後不再更新一般 TX 的等待狀態。                             |
| `txDropCount`       | Ping 回覆或訂閱回報無法加入一般 TX 佇列的幀數。一次回報若有三幀入列失敗就加三。Mailbox 暫滿或 `Board_Send()` 失敗不計入。  |
| `invalidFrameCount` | 一般命令 ID 0 ～ 15 的 DLC 過短、超過 8，或 Ping 的 DLC 不是 0 或 8 時，逐幀累加。被過濾的延伸幀、遠端幀及未知 ID 不計入。 |
| `faultDetail`       | RX 中斷先記下明細，再通知前景。前景也會檢查 FIFO 溢位及一般 TX 故障。進入停機時只保留與首次鎖定故障相符的明細。            |

| 值  | `AppCanFaultDetail`           | 觸發條件                                                           | 整手錯誤碼                                |
| --- | ----------------------------- | ------------------------------------------------------------------ | ----------------------------------------- |
| 0   | `CAN_DETAIL_NONE`             | 沒有 RX／TX 明細。Bus-off 與啟動失敗各有獨立錯誤碼。               | 無故障或其他錯誤，例如 `0x0503`、`0x0504` |
| 1   | `CAN_DETAIL_RX_FIFO_OVERRUN`  | RX 中斷或前景讀到硬體 FIFO0 溢位旗標。                             | `0x0501`                                  |
| 2   | `CAN_DETAIL_RX_QUEUE_FULL`    | 已取出硬體幀，但軟體 RX 佇列已滿。                                 | `0x0501`                                  |
| 3   | `CAN_DETAIL_RX_READ_FAILED`   | 一般 RX 中斷呼叫 `HAL_CAN_GetRxMessage()` 失敗。                   | `0x0501`                                  |
| 4   | `CAN_DETAIL_TX_SUBMIT_FAILED` | 一般 TX 取出待送幀後，`Board_Send()` 回傳失敗。                    | `0x0502`                                  |
| 5   | `CAN_DETAIL_TX_STALLED`       | 一般 TX 仍有待送幀，前景檢查到連續至少 100 ms 未成功提交任何一幀。 | `0x0502`                                  |

[AppCan_Init()](My_App/app_can.c#L6) 將七個欄位歸零。兩個計數器到 `UINT32_MAX` 即停止累加，ID 15 的 B0 bit 7 只清除整手累積警告，保留關節警告及計數器的值。停機後的 [service_halted_can()](#service_halted_can-在停機後做什麼) 不再更新這兩個計數器或改寫故障明細。明細只保存在 RAM，ID 100／101 仍使用原本的 8 bytes，CAN RX／TX 故障的 B5 維持 0。

### 整手與關節警告

**Watch 與 CAN 共用 `hand_control.status.warningFlags`。** bit 0 ～ 5 累積整手事件，bit 6 保留，bit 7 表示仍有關節警告。[AppCan_BuildStatus()](My_App/app_can.c#L16) 直接將這份狀態編成 ID 100 或 101。比對時以組包當下為準，已入列的封包會保留當時的值。警告可與致命故障並存，判斷是否停機要看 `state`。

| 遮罩   | 整手警告                   | 設定時機                                                                                       |
| ------ | -------------------------- | ---------------------------------------------------------------------------------------------- |
| `0x01` | `HAND_WARN_DXL_CRC`        | 控制讀取收到 CRC 錯誤。                                                                        |
| `0x02` | `HAND_WARN_DXL_RX_TIMEOUT` | 控制讀取接收逾時，即使本組態不允許略過也會記錄。                                               |
| `0x04` | `HAND_WARN_DXL_FRAME`      | 控制讀取回報 Header 或 Length 錯誤。                                                           |
| `0x08` | `HAND_WARN_DXL_RECOVERED`  | 略過後首次完成一整輪有效控制。                                                                 |
| `0x10` | `HAND_WARN_CAN_TX_DROP`    | Ping 回覆或訂閱回報無法加入 TX 佇列。持續無法送出另有 TX 停機條件。                            |
| `0x20` | `HAND_WARN_CAN_INVALID`    | [AppCan_ProcessFrame()](My_App/app_can.c#L36) 發現已處理 ID 的 DLC 不符。ID 大於 15 直接忽略。 |
| `0x40` | 保留                       | PA0 急停改由 `errorCode = 0x0601` 表示。                                              |
| `0x80` | `HAND_WARN_FINGER`         | 任一有效關節有 `warning_code[j] != 0` 即設為 1。清除最後一個關節警告時歸零，無須等 Ping。  |

[單指程式](My_Finger/finger_runtime.c#L71) 將下表的警告分別累積在 `model->fingers[i]->controller.warning_code[j]`。關節警告本身不會觸發 `latch()` 或主動發送 ID 100。即使軌跡已恢復正常，只要警告碼尚未清除，`HAND_WARN_FINGER` 就會保留。

[Hand_ApplyCommand()](My_Hand/hand_command.c#L61) 處理手指命令後，以及 [Hand_Compute()](My_Hand/hand_control.c#L151) 更新手指控制後，都會呼叫 [Hand_RefreshFingerWarning()](My_Hand/hand_command.c#L91) 更新 bit 7。若某指控制失敗，也會先更新摘要再鎖定故障。這項檢查與 ID 102 共用 [finger_warning_mask()](My_Hand/hand_command.c#L82)，只檢查 `j < joint_num` 的關節。

`HAND_WARN_FINGER` 只表示有警告，實際原因要讀 ID 103。例如關節碼 `0x01` 表示佇列滿，回報到整手的是 `0x80`，避免和整手的 CRC 警告 `0x01` 混淆。

| 遮罩   | 關節警告                        | 設定時機                                                   |
| ------ | ------------------------------- | ---------------------------------------------------------- |
| `0x01` | `WARNING_TRAJECTORY_QUEUE_FULL` | 軌跡點加入佇列失敗。                                       |
| `0x02` | `WARNING_NO_TRAJ_IN_QUEUE`      | 進入位置模式或啟用軌跡時，無法取得第一段。                 |
| `0x04` | `WARNING_TRAJ_ABORTED`          | 位置控制的軌跡進度介於 0.01 與 0.9999 之間，且佇列已停用。 |

**清除時要看 ID 15 的 B0。** 命令的 `CAN_CLEAR_HAND_WARNING` 與回報的 `HAND_WARN_FINGER` 數值同為 `0x80`，分屬不同封包，含義如下。

| ID 15 B0                             | 執行結果                                                                                                                                                         |
| ------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `0x80`（bit 7）                      | 只清除整手累積警告（bit 0 ～ 5）。仍有關節警告時，`status.warningFlags` 的 bit 7 保持為 1。                                                                      |
| `0x01`、`0x02`、`0x04`（bit 0 ～ 2） | 分別選擇拇指、食指、中指，可組合使用。[Finger_ClearWarnings()](My_Finger/finger_runtime.c#L163) 清除所選手指各關節的警告並將軌跡進度歸零。整手累積警告保持原值。 |
| `0x87`                               | 同時清除整手累積警告與三指關節警告，三指軌跡進度歸零。                                                                                                           |

ID 15 不會清除 `fault`、`stop`、通訊次數或時限。`HALTED` 期間不處理 ID 15，故障通知與停機後的 Ping 都會回報停機時保留的關節警告摘要。

### HandStopRecord 如何轉成 stopFlags

[stop_flags()](My_Hand/hand_fault.c#L242) 只將部分資訊放進 CAN。Sync Write 沒有逐顆 ACK，因此「已嘗試」、「傳送完成」和「已讀回」必須分開看。

| `stop` 欄位              | 何時有效                                                                     | `status.stopFlags` 對應                                   |
| ------------------------ | ---------------------------------------------------------------------------- | --------------------------------------------------------- |
| `attempted`              | 已進入馬達停機處理，Bus 仍可能無法使用。                                     | 無單獨位元                                                |
| `zeroCurrentAttempted`   | 開始嘗試寫整組零命令。                                                       | `0x0200` `HAND_STOP_ZERO_ATTEMPTED`                       |
| `zeroCurrentWriteResult` | 零電流群寫的 `DXL_Result`。只有上欄為 true 才可解讀，預設的 0 不能證明成功。 | 無單獨位元                                                |
| `zeroCurrentSent`        | 群寫回傳 `DXL_OK`。                                                          | `0x0400` `HAND_STOP_ZERO_SENT`                            |
| `zeroCurrentMask`        | bit i 表示該軸 Goal Current 已讀回 0。部分結果只留在 RAM。                   | 全九軸皆確認才設 `0x0800` `HAND_STOP_ZERO_CONFIRMED`      |
| `fallbackUsed`           | 曾嘗試零電流但未完整確認，轉向關扭矩。                                       | `0x1000` `HAND_STOP_FALLBACK_USED`                        |
| `torqueOffSent`          | 全組關扭矩群寫完成。部分群組或單顆成功仍可為 false。                         | 無單獨位元                                                |
| `torqueOffMask`          | bit i 表示讀回該軸 Torque Enable 已關閉。                                    | bit 0 ～ 8 原樣保留，`0x01FF` `HAND_STOP_TORQUE_OFF_MASK` |

[08 手型軸表](My_Hand/hand_model_08.c#L14) 的 bit 0 ～ 2 為拇指 ID 1 ～ 3，bit 3 ～ 5 為食指 ID 4 ～ 6，bit 6 ～ 8 為中指 ID 7 ～ 9。例如 `torqueOffMask = 0x01F7` 缺 bit 3，代表尚未確認食指第一軸 ID 4 的扭矩狀態。未確認可能是讀取失敗，無法據此判定該軸仍啟用。

**判讀停機完成度時，先查 bit 11，再查低九位。** `0x0E00` 表示九軸零目標均已讀回。`0x01FF` 表示直接走關扭矩流程且九軸都已確認。若 bit 11 未設且低九位不齊，韌體沒有確認任一整組結果。`HALTED` 只代表軟體停止正常控制，零目標讀回也無法證明實際電流或機構速度為零。

### CAN 封包判讀

[AppCan_EncodeStatus()](My_App/app_can_codec.c#L105) 使用 8 bytes，多位元組欄位低位在前。ID **100** 是停機處置後的單次事件傳送嘗試，ID **101** 回覆 ID **0** 的 Ping（DLC 0 或 8）。[service_halted_can()](My_App/app.c#L34) 只處理故障事件與 Ping。若 CAN 無法啟動、Bus-off 或傳送失敗，可能收不到事件。轉換中的 `STOPPING`、`DEGRADED` 也未必能被即時查到。

| 位置    | 內容                                                                                                              |
| ------- | ----------------------------------------------------------------------------------------------------------------- |
| B0      | `status.state`                                                                                                    |
| B1 ～ 2 | `status.errorCode`                                                                                                |
| B3 ～ 4 | [警告旗標](#整手與關節警告)。B3 bit 0 ～ 5 為整手累積警告，bit 6 保留，bit 7 為 `status.warningFlags` 中的 `HAND_WARN_FINGER`。B4 為高位元組。 |
| B5      | `status.dxlDetail`。手指控制失敗（`0x0402`）沒有 DXL 錯誤，這個 byte 為 `0x00`。                                  |
| B6 ～ 7 | `status.stopFlags`                                                                                                |

[ID 102](My_App/app_can_codec.c#L119) 只回報單指資訊。B4 的 bit j 表示該指第 j 個關節有警告，B5 ～ 7 保留且固定為 `00 00 00`。要查該關節的 `warning_code[j]`，讀 ID 103 的 B6 ～ 7。要查整手狀態與警告，送 ID 0 Ping 並讀取 ID 101 的 B0 與 B3 ～ 4。

## 逐步案例

以下沿著韌體實際分支走讀。部分測試會覆寫 `hand_policy.h` 的預設值，組態見 [run_phase5.py](tests/run_phase5.py#L23) 和[測試說明](tests/README.md)。封包以十六進位顯示，假設沒有其他警告。

- **繼續運行與復原判斷**　[無效命令](#命令太短只留警告) · [單次 CRC 復原](#一次-crc-後恢復控制) · [復原失敗的分支](#同樣的-crc-為何得到不同錯誤碼)
- **停止控制**　[外部急停](#pa0-外部急停) · [寫入超限](#寫入電流超限) · [食指控制無效](#從食指模式無效追到停機) · [馬達 Alert](#馬達-id-7-回報硬體-alert) · [開機缺一軸](#開機找不到馬達-id-4) · [CAN 本身故障](#can-無法正常收發)
- **進入 `Error_Handler()`**　[CAN 初始化與診斷啟動失敗](#同樣是-can-啟動失敗卻停在不同位置)

### 命令太短只留警告

1. 正常運轉時收到 ID 1 的模式命令，DLC 只有 1。中斷先將這一幀放入 RX 佇列。
2. 前景的 `AppCan_ProcessFrame()` 發現至少需要 2 bytes，跳過解碼。手指的模式命令沒有更新，`invalidFrameCount` 從 0 變為 1，`warningFlags = 0x20`。
3. 下一拍照常控制，`state = RUNNING`、`errorCode = 0`。再送 ID 15、B0 = `0x80` 後，警告歸零，計數仍為 1。可對照 [test_app.c](tests/test_app.c#L469)。

**若同時有關節警告，清除結果會不同。** [回放測試](tests/test_replay.c#L240) 讓拇指第一關節的軌跡佇列滿，再送一筆 DLC 不足的命令。每一步先讀取 `status.warningFlags`，再送 ID 0 查詢。

| 操作                                                    | Watch 的 `status.warningFlags` | ID 101 的 B3 | 原因                                                                                           |
| ------------------------------------------------------- | ------------------------------ | ------------ | ---------------------------------------------------------------------------------------------- |
| 拇指 `warning_code[0] = 0x01`，同時發生無效 DLC         | `0xA0`                         | `0xA0`       | `0x20` 與關節警告摘要 `0x80` 做位元 OR。                                                       |
| 送 ID 15，B0 = `0x80`                                   | `0x80`                         | `0x80`       | 無效 DLC 警告已清，拇指仍有警告。                                                              |
| 中指第三關節也出現軌跡中止警告，再送 ID 15，B0 = `0x01` | `0x80`                         | `0x80`       | 拇指已清，中指仍有警告。中指 ID 102 的 B4 為 `0x04`，ID 103 的關節 2 回報 B6 ～ 7 為 `04 00`。 |
| 送 ID 15，B0 = `0x04`                                   | `0x00`                         | `0x00`       | 最後一個關節警告已清，無須再送 `0x80`。                                                        |

### 一次 CRC 後恢復控制

以 [App 復原測試](tests/test_app.c#L412) 為例，已成功寫入過電流，三指模式、電流與收發狀態都符合資格。這時收到一筆長度正確但 CRC 錯誤的 Fast 群讀回覆。

| 時點                     | 這一步看見什麼                                                                                          | 控制與 CAN 的結果                                                                               |
| ------------------------ | ------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------- |
| 第 N 輪讀取失敗          | `lastErrorDiag.result = DXL_ERR_CRC`，`consecutiveErrors = 1`，`warningFlags = 0x01`                    | 進入 `DEGRADED`，`recoveryPending = true`，`fault.source = HAND_FAULT_NONE`。本輪寫入次數不變。 |
| 上位機送 Ping            | 模擬時鐘經過 500 µs，`Hand_MonitorDxlRecovery()` 觀察到 `quietUs >= 500`                                | Ping 留在 RX 佇列，尚未回覆。                                                                   |
| 第 N+1 輪開始            | 最後取樣仍安靜，`DXL_RecoverBus()` 回傳 `DXL_OK`。`recoveryPending = false`，`consecutiveErrors` 仍為 1 | 可以重新讀取，PD11 仍亮。此時若再出錯，尚未算作復原成功。                                                  |
| 新回授、運算與寫入都成功 | `recoveryCount` 加一，`consecutiveErrors = 0`，`windowErrors` 仍為 1，`warningFlags = 0x09`             | 回到 `RUNNING`，PD11 熄滅。只送出一次新的正常電流命令。                                                    |
| 下一次空檔               | `App_Poll()` 取出先前的 Ping                                                                            | ID 101 回覆 `00 00 00 09 00 00 00 00`。B0 為 0，B3 的 `0x09` 同時保留 CRC 與復原紀錄。          |

[另一組回授測試](tests/test_recovery.c#L101) 在等待期間模擬遲到資料。先看到 `quietUs = 0`，下次取樣才重新起算。復原後的實際 `sampleUs` 介於 3400 和 3420 µs 之間，測試也檢查關節速度差分用了這個間隔，觀測器的 `est_z3` 已歸零。

### 同樣的 CRC 為何得到不同錯誤碼

以下分別比較 CRC 發生的時機與容錯設定。除了開機試讀外，都從正常控制中的 CRC 開始。只要鎖定致命故障，接著就由 App 走[停機流程](#停機流程與確認結果)。

| 改變哪個條件                                 | 依序發生什麼事                                                                                                 | 最先鎖定的主碼                 |
| -------------------------------------------- | -------------------------------------------------------------------------------------------------------------- | ------------------------------ |
| [開機設定前試讀](tests/test_control.c#L235)  | `Hand_Prepare()` 測試群組 → CRC 失敗 → 尚未進入正常控制，不走 `Hand_OnReadError()`                             | `0x0101` 初始化失敗            |
| [關閉容錯](tests/test_app.c#L391)            | `HAND_DXL_MODE_MASK = 0` → 上一輪無沿用資格 → 第一筆 CRC 即停機                                                | `0x0206` 讀取失敗              |
| [上一輪電流不同](tests/test_recovery.c#L64)  | 模擬馬達允許該輸出。−500 mA 時可略過一次 → 恢復後成功送出 501 mA → `previousAllowed = false` → 下一次 CRC 停機 | `0x0206`，並未觸發馬達電流限制 |
| [只容許連續一次](tests/test_recovery.c#L141) | 第一次略過 → 匯流排復原 → 新讀取仍有 CRC → `consecutiveErrors = 2`，超過 1                                     | `0x0201` 連續超限              |
| [一秒內反覆失敗](tests/test_recovery.c#L123) | 前四次 CRC 後各完成一輪正常控制 → 連續次數歸零，窗口仍累計 → 第五次 CRC                                        | `0x0202` 窗口超限              |
| [容許連續兩次](tests/test_app.c#L421)        | 兩次 CRC 都獲准略過 → 尚未到第三次讀取 → 前景在 `lastValidFeedbackUs + 4300` 取樣，`stale()` 成立              | `0x0203` 過舊，細碼仍為 13     |
| [下一拍仍有資料](tests/test_recovery.c#L162) | 第一次略過 → 下一拍最後取樣不安靜 → `quietUs = 0` → 未達 300 µs，無法復原                                      | `0x0204` 復原失敗，細碼 21     |
| [DMA 未正常停收](tests/test_recovery.c#L176) | 主結果為 CRC → `readDiag.rxStopResult = DXL_ERR_DMA_STOP` → 即使次數未超限也禁止略過                           | `0x0206`，另查 `rxStopResult`  |

**若錯誤改成接收逾時呢？** [預設不允許略過逾時](tests/test_recovery.c#L87)，運轉中 `DXL_ERR_RX_TIMEOUT` 直接報 `0x0206`。若九軸零目標均已確認，ID 100 可為 `03 06 02 02 00 07 00 0E`。B3 的 `0x02` 是逾時警告，B5 的 7 是 DXL 詳細碼。[開放逾時的測試](tests/test_recovery.c#L148) 設 `HAND_DXL_ALLOW_TIMEOUT = 1` 且其他資格都通過，結果是略過一輪，下一輪成功恢復。

### 寫入電流超限

運轉中[寫入目標電流](My_Hand/hand_control.c#L111)回報 `DXL_ERR_LIMIT`，這裡直接進入停機。從上往下讀，縮排表示進入子函式，`return` 表示把控制權交還給上一層。圖中省略與故障無關的步驟。

```text
App_Poll()
    呼叫 Hand_Step()
        呼叫 Hand_WriteCurrents()，收到 DXL_ERR_LIMIT
        呼叫 Hand_Fail(h, HAND_FAULT_WRITE, DXL_ERR_LIMIT)
            呼叫 latch()
                記錄 WRITE、0x0302，設定 STOPPING
                return true                  回到 Hand_Fail()
            return                           回到 Hand_Step()
        呼叫 on_time()
            呼叫 Hand_CheckAndLatchFaults()，收到 true（fault.source 已鎖定）
            return false                     回到 Hand_Step()
        return HAND_STEP_FATAL               回到 App_Poll()
    判斷 step == HAND_STEP_FATAL 成立
    呼叫 halt_on_fault()
```

這裡 [Hand_Fail()](My_Hand/hand_fault.c#L86) 回傳型別是 `void`。`latch()` 的 `true` 只表示這次成功記下首筆故障。[on_time()](My_Hand/hand_control.c#L35) 讀到已鎖定的故障才回傳 `false`，最後 [App_Poll()](My_App/app.c#L166) 依 `HAND_STEP_FATAL` 決定停機。

此時 `fault.source = HAND_FAULT_WRITE`，`errorCode = 0x0302`，細碼為 23。若停機時連零電流群寫也回報 `DXL_ERR_LIMIT`，則 `stop.zeroCurrentSent = false`，轉向關扭矩。原始錯誤仍為 `0x0302`，見[停機備援測試](tests/test_control.c#L215)。

### 從食指模式無效追到停機

假設九軸已正常控制，這一輪回授成功，但食指的 `controller.control_mode` 為 99。以下將兩段模擬串起來看，可分別對照 [test_recovery.c](tests/test_recovery.c#L210) 和 [test_control.c](tests/test_control.c#L199)。

1. [Finger_UpdateControl()](My_Finger/finger_runtime.c#L197) 找不到對應模式，回傳 `FINGER_INVALID_MODE`。[Hand_Compute()](My_Hand/hand_control.c#L151) 知道正在算第幾指，呼叫 `Hand_FailFingerControl(h, 1, result)` 後返回。
2. `latch()` 接受第一筆故障，同時填入 `fault.source = HAND_FAULT_COMPUTE`、`fault.dxlResult = DXL_OK`、`status.errorCode = 0x0402`、`status.dxlDetail = 0`，並切到 `STOPPING`。接著 `Hand_FailFingerControl()` 補上 `fault.fingerIndex = 1`、`fault.fingerResult = FINGER_INVALID_MODE`。
3. `Hand_Compute()` 回傳型別是 `void`。[Hand_Step()](My_Hand/hand_control.c#L107) 在運算後透過 `on_time() → Hand_CheckAndLatchFaults()` 看到故障，回傳 `HAND_STEP_FATAL`。本輪不會把剛算到一半的正常電流命令送出去。
4. [App_Poll()](My_App/app.c#L163) 收到 `HAND_STEP_FATAL`，進入停機。假設零電流群寫成功，第二軸讀回失敗，接著九軸都確認關閉扭矩，則 `stop.zeroCurrentMask = 0x0001`、`stop.fallbackUsed = true`、`stop.torqueOffMask = 0x01FF`。
5. 處置結束後 `status.state = HALTED`、`status.stopFlags = 0x17FF`。**首次故障仍是食指控制無效，錯誤碼仍為 `0x0402`。** 後續讀回失敗影響停機結果，沒有蓋掉原始原因。

若沒有其他警告，ID 100 與後續 ID 101 的[資料段](tests/test_replay.c#L226)都是 `03 02 04 00 00 00 FF 17`。B1 ～ 2 表示 `0x0402`，B5 為 0，因為 `Hand_FailFingerControl()` 記錄的是 `DXL_OK`。中指力投影失敗也會得到 `0x0402`，但 [Watch 會看到](tests/test_recovery.c#L223) `fingerIndex = 2`、`fingerResult = FINGER_PROJECTION_FAILED`。

### 馬達 ID 7 回報硬體 Alert

1. [模擬馬達測試](tests/test_control.c#L163) 的第七軸在回授中回報 `deviceError[6] = 0x80`。馬達庫回傳 `DXL_ERR_HW_ALERT`，[Hand_Step()](My_Hand/hand_control.c#L94) 將讀取結果交給 `Hand_OnReadError()`。Alert 不可略過，所以這輪在讀取階段就中止，沒有執行 Finger 運算。
2. `fault.source = HAND_FAULT_READ` 表示在讀取階段發現，`fault.dxlResult = DXL_ERR_HW_ALERT` 表示馬達回報的原因。對外主碼為 `0x0301`，細碼為 19。
3. 停機時直接嘗試關扭矩，再讀取該軸的硬體錯誤暫存器。測試中 `fault.hardwareStatusMask = 0x0040` 表示 bit 6 有效，`fault.hardwareStatus[6] = 0x04` 才是讀到的內容。這兩個值都不能取代 `stop.torqueOffMask`。

### 開機找不到馬達 ID 4

1. 在 [App 開機故障測試](tests/test_app.c#L223) 中，`Hand_Prepare()` 逐顆檢查到 ID 4 時逾時，`startupMotorId = 4`。這時還未進入正常控制，`fault.source = HAND_FAULT_INIT`、`errorCode = 0x0101`、`dxlDetail = 7`。
2. `App_Init()` 收到失敗，呼叫 `halt_on_fault()`。因為 `controlReady = false`，跳過零電流群寫，直接嘗試關扭矩。讀回遮罩為 `0x01F7`，唯獨 bit 3 缺少確認。
3. 一般 CAN 尚未啟動，改由 `Board_StartDiagnosticCAN()` 啟動。Mailbox 忙碌時 `faultEventPending = true`，有空位後才嘗試送出 ID 100，依編碼可得 `03 01 01 00 00 07 F7 01`。
4. 後續 Ping 仍可取得 ID 101。這表示診斷程式在運作，ID 4 的扭矩狀態仍未確認。

### CAN 無法正常收發

| 情境                                                  | 第一個線索                                                                                                                           | 前景判斷與停機結果                                                                                                  |
| ----------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------- |
| [RX 佇列滿](tests/test_app.c#L372)                    | 中斷先寫 `app_can.health.faultDetail = 2` 和 `pendingIrqFault = HAND_FAULT_CAN_RX`。此刻 `fault.source` 仍可能是 `HAND_FAULT_NONE`。 | 前景鎖定 `0x0501` → 停用正常收發 → 診斷改從硬體 FIFO 取 Ping。ID 100 的 B5 仍為 0。                                 |
| [TX 佇列滿且 Mailbox 一直忙碌](tests/test_app.c#L336) | 新回覆入列失敗，`txDropCount` 加一、警告 `0x10`，控制繼續。                                                                          | 已有待送幀連續 100 ms 無法提交 → 鎖定 `0x0502`、明細 5 → Mailbox 有空位才嘗試送事件。                               |
| [一般 TX 直接提交失敗](tests/test_app.c#L484)         | `Board_Send()` 回傳 false。                                                                                                          | 立即鎖定 `0x0502`、明細 4。若 ID 100 的提交也失敗，該事件不再重送。之後 Mailbox 恢復仍可回覆 Ping。                 |
| [Bus-off 與 RX 錯誤同時待處理](tests/test_app.c#L362) | `App_Poll()` 先檢查到 Bus-off，再查看中斷紀錄。                                                                                      | `0x0503` 先鎖定，停機後 `faultDetail = 0`。Bus-off 期間 `service_halted_can()` 直接返回，`faultEventPending` 保留。 |

### 同樣是 CAN 啟動失敗卻停在不同位置

以下依板端原始碼推演。離線 App 測試使用模擬的板級服務，不會實際進入 MCU 的無限迴圈。

1. **先找失敗點。** 若 [MX_CAN1_Init()](Core/Src/can.c#L52) 內的 `HAL_CAN_Init()` 失敗，直接呼叫 `Error_Handler()`。這時 [main()](Core/Src/main.c#L98) 尚未呼叫 `App_Init()`，沒有機會鎖定 `0x0504`、嘗試停機或回覆 Ping。
2. **若初始化已通過，改看 App。** 若是 [Board_StartCAN()](My_App/app.c#L89) 失敗，`App_Init()` 先以 `HAND_FAULT_CAN_START` 鎖定 `0x0504`，再執行 `halt_on_fault()`。完成馬達停機處置後，`state = HALTED`。
3. **最後看診斷 CAN。** 若 `Board_StartDiagnosticCAN()` 成功，就留在主迴圈處理 ID 100 和 Ping。若也失敗，`Board_Fatal()` 呼叫 `Error_Handler()`。此時同樣無法回覆 Ping，但除錯器仍可讀到 `0x0504` 及 `stopFlags`。
