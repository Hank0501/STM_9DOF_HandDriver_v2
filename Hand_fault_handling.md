# 九軸機器手的錯誤處理與狀態判讀

從 `hand_control.status.state` 看**目前走到哪一步**，從 `hand_control.fault` 查**最先鎖定了什麼故障**，再從 `hand_control.stop` 確認**停機做了什麼、哪些軸有回覆**。若系統曾短暫失去回授又恢復，優先看 `hand_control.dxlComm` 和 `status.warningFlags`，此時 `fault.source` 仍可能是 `HAND_FAULT_NONE`。

下文以 `h` 代表 [App 持有的 hand_control](My_App/app.c#L16)，欄位名稱省略 `h->`。軸、手指、關節索引均從 0 開始。CAN ID 用十進位，`0x` 開頭的值用十六進位。

[故障傳遞](#故障如何傳到整手) · [停機後的 CAN 輪詢](#fault_poll-在停機後做什麼) · [整手狀態與啟動](#整手狀態與啟動) · [欄位速查](#handcontrolcontext-欄位速查) · [讀取容錯](#讀取失敗的兩條路) · [來源與錯誤碼](#故障來源與錯誤碼) · [DXL 診斷](#dxl-診斷與詳細碼) · [CAN 通訊狀態](#can-通訊狀態與故障明細) · [警告](#整手與關節警告) · [停機結果](#停機流程與確認結果) · [CAN 封包](#can-封包判讀)

## 故障如何傳到整手

**整手致命故障有一個共同記錄點 [latch()](My_Hand/hand_fault.c#L70)。** 各模組先決定錯誤要告警、略過一輪，還是停機。一般故障經過 `Hand_Fail()`，單指控制失敗經過 `Hand_FailFingerControl()`，通訊容錯超限可直接呼叫 `latch()` 指定更精確的錯誤碼。停機動作由 App 的 [halt_on_fault()](My_App/app.c#L223) 統籌。

| 事件從哪裡來 | 哪一層決定如何處理 | 致命時如何記錄 |
|---|---|---|
| 馬達啟動檢查或正常寫入失敗 | [hand_xm430.c](My_Hand/hand_xm430.c) 或 `Hand_Step()` 檢查回傳值 | `Hand_Fail() → latch()` |
| 運轉中讀取回授失敗 | `Hand_OnReadError()` 決定是否可略過，復原期間另查時限 | `Hand_Fail() → latch()`，或直接 `latch()` |
| 單指控制回傳非 `FINGER_OK` | `Hand_Compute()` 保留失敗的手指索引及原因 | `Hand_FailFingerControl() → latch()` |
| CAN RX 或 UART 中斷 | 中斷記錄旗標，`Hand_PollFaults()` 在前景讀取 | `Hand_Fail() → latch()` |
| 排程、CAN 或計時器檢查失敗 | `Hand_Step()`、`on_time()`、`App_Init()` 或 `App_Poll()` | `Hand_Fail() → latch()` |

### 誰在故障後呼叫停機

**`latch()` 負責記錄故障，`App_Init()` 或 `App_Poll()` 負責呼叫 `halt_on_fault()`。** `latch()` 將 `status.state` 改成 `STOPPING` 後就返回呼叫端。單純改變狀態不會自動執行停機函式。

以運轉中[寫入目標電流失敗](My_Hand/hand_control.c#L109)為例。從上往下讀，縮排表示進入子函式，`return` 表示把控制權交還給上一層。圖中省略與故障無關的步驟。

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
            呼叫 Hand_PollFaults()，收到 true（fault.source 已鎖定）
            return false                     回到 Hand_Step()
        return HAND_STEP_FATAL               回到 App_Poll()
    判斷 step == HAND_STEP_FATAL 成立
    呼叫 halt_on_fault()
```

這裡 [Hand_Fail()](My_Hand/hand_fault.c#L85) 回傳型別是 `void`。`latch()` 的 `true` 只表示這次成功記下首筆故障。[on_time()](My_Hand/hand_control.c#L34) 讀到已鎖定的故障才回傳 `false`，最後 [App_Poll()](My_App/app.c#L167) 依 `HAND_STEP_FATAL` 決定停機。

其他路徑由各自的條件決定何時呼叫 `halt_on_fault()`。

| App 當時在執行什麼 | 進入停機的條件 |
|---|---|
| [App_Init() 初始化](My_App/app.c#L53) | `Hand_Attach()`、`Hand_Prepare()`、`Hand_Enable()` 或 `Hand_ReadInitialFeedback()` 回傳 `false`。若是板端 CAN 或排程計時器啟動失敗，App 先呼叫 `Hand_Fail()`，再呼叫 `halt_on_fault()`。 |
| [App_Poll() 進入控制週期](My_App/app.c#L165) | `Hand_Step()` 回傳 `HAND_STEP_FATAL`。若回傳 `HAND_STEP_SKIPPED`，本次輪詢直接返回，後續走通訊復原。 |
| [App_Poll() 一般輪詢](My_App/app.c#L146) | 在開頭檢查、觀察通訊復原後或 CAN 處理結尾，`Hand_PollFaults()` 回傳 `true`。若在 [CAN 回報迴圈](My_App/app.c#L190) 發現故障，該處先 `return`，下一次 `App_Poll()` 才在開頭處理。 |

### 停機後如何進入診斷

[halt_on_fault()](My_App/app.c#L223) 內的執行順序如下。

1. `Board_StopIO()` 停止正常排程及一般 CAN 收發。
2. [Hand_StopOnFault()](My_Hand/hand_fault.c#L248) 呼叫 `Hand_TryStopMotors()` 記錄 `stop`，再將 `stop_flags()` 的回傳值存入 `status.stopFlags`，最後由 `Hand_StopOnFault()` 設定 `HALTED`。
3. 若 `app_can.health.started` 為 false，嘗試 `Board_StartDiagnosticCAN()`。若仍失敗，進入 `Board_Fatal() → Error_Handler()`，不會執行 `fault_poll()`。
4. 若 CAN 已啟動，設定 `app_can.health.faultEventPending = true`，在 `halt_on_fault()` 內先呼叫一次 [fault_poll()](My_App/app.c#L35)。返回 [main() 主迴圈](Core/Src/main.c#L105) 後，每次 [App_Poll()](My_App/app.c#L140) 看到 `HALTED` 都只呼叫 `fault_poll()` 隨即返回，不會重做停機。

上述流程適用於由前景程式處理的整手故障。「前景」指 `main()` 呼叫的 `App_Init()`、`App_Poll()` 及其子函式。CubeMX 周邊初始化、TIM2 啟動等失敗可能直接進 [Error_Handler()](Core/Src/main.c#L385) 關中斷並停在迴圈，無法保證有 `HandFaultRecord` 或 CAN 通知。

### fault_poll 在停機後做什麼

**`fault_poll()` 讓上位機在機器手已停機時，仍能透過 CAN 查到故障原因與停機結果。** 它每次只處理一輪診斷通訊就返回。第一次由 `halt_on_fault()` 呼叫，之後由主迴圈的 `App_Poll()` 反覆呼叫，所以即使上位機錯過第一次通知，仍可稍後送 Ping 查詢。

| 函式 | 使用時機 | 處理的問題 |
|---|---|---|
| [Hand_PollFaults()](My_Hand/hand_fault.c#L229) | 初始化、控制與通訊復原期間 | 有沒有故障需要中止正常工作？檢查中斷旗標、UART 錯誤及已鎖定的故障。 |
| [fault_poll()](My_App/app.c#L35) | `HALTED`，停機處置已結束 | 如何把已記錄的 `hand_control.status` 送給上位機？不再讀寫馬達、重做停機或解除故障。 |

每次呼叫依序執行以下三步。

1. **檢查 CAN。** 若 CAN 尚未啟動或正在 Bus-off，立即返回，保留尚未送出的事件。
2. **主動通知一次（ID 100）。** `app_can.health.faultEventPending` 為 true 且有空的傳送 Mailbox 時，先清除此旗標，再呼叫 `Board_Send()`。沒有空位就留到下一輪。若已呼叫 `Board_Send()` 卻失敗，程式不會自動重送這筆事件。
3. **回覆查詢（ID 0 → ID 101）。** [Board_ReadDiagnostic()](Core/Src/main.c#L239) 每輪直接從 CAN FIFO0 最多取一幀。只有標準資料幀、ID 0、DLC 為 0 或 8，且有空的傳送 Mailbox，才嘗試回覆 ID 101。已取出的 Ping 若無法回覆，不會留到下輪，上位機可再次查詢。

停機時停用了一般 CAN 接收中斷通知，診斷改由前景直接讀取硬體 FIFO，不經一般 RX、TX 軟體佇列。模式切換、軌跡、力控及清警告等指令即使被讀到也不執行。

例如上位機在停機後才連線，可以送出 **ID 0、DLC 0**。收到的 ID 101 與原本 ID 100 使用[相同的 8 bytes 狀態格式](#can-封包判讀)。回覆中的 `HALTED` 表示韌體已停止正常控制，還要看 `stopFlags` 才知道哪些停機動作已確認。可對照[傳送暫時無空位](tests/test_app.c#L153)及[事件送出失敗後重複 Ping](tests/test_app.c#L343)的測試。

### 從食指模式無效追到停機

假設九軸已正常控制，這一輪回授成功，但食指的 `controller.control_mode` 為 99。這個例子可對照 [test_recovery.c](tests/test_recovery.c#L210) 和 [test_control.c](tests/test_control.c#L197) 的兩段測試。

1. [Finger_UpdateControl()](My_Finger/finger_runtime.c#L197) 找不到對應模式，回傳 `FINGER_INVALID_MODE`。[Hand_Compute()](My_Hand/hand_control.c#L150) 知道正在算第幾指，呼叫 `Hand_FailFingerControl(h, 1, result)` 後返回。
2. `latch()` 接受第一筆故障，同時填入 `fault.source = HAND_FAULT_COMPUTE`、`fault.dxlResult = DXL_OK`、`status.errorCode = 0x0402`、`status.dxlDetail = 0`，並切到 `STOPPING`。接著 `Hand_FailFingerControl()` 補上 `fault.fingerIndex = 1`、`fault.fingerResult = FINGER_INVALID_MODE`。
3. `Hand_Compute()` 回傳型別是 `void`。[Hand_Step()](My_Hand/hand_control.c#L102) 在運算後透過 `on_time() → Hand_PollFaults()` 看到故障，回傳 `HAND_STEP_FATAL`。本輪不會把剛算到一半的正常電流命令送出去。
4. [App_Poll()](My_App/app.c#L165) 收到 `HAND_STEP_FATAL`，進入停機。假設零電流群寫成功，第二軸讀回失敗，接著九軸都確認關閉扭矩，則 `stop.zeroCurrentMask = 0x0001`、`stop.fallbackUsed = true`、`stop.torqueOffMask = 0x01FF`。
5. 處置結束後 `status.state = HALTED`、`status.stopFlags = 0x17FF`。**第一次故障仍是食指控制無效，錯誤碼仍為 `0x0402`。** 後續讀回失敗影響停機結果，沒有蓋掉原始原因。

### 如果換成馬達 ID 7 回報硬體 Alert

[模擬馬達測試](tests/test_control.c#L161) 的第七軸在回授中回報 `deviceError[6] = 0x80`。馬達庫回傳 `DXL_ERR_HW_ALERT`，[Hand_Step()](My_Hand/hand_control.c#L93) 將讀取結果交給 `Hand_OnReadError()`。Alert 不可略過，所以這輪在讀取階段就中止，沒有執行 Finger 運算。

- `fault.source = HAND_FAULT_READ` 表示在讀取階段發現，`fault.dxlResult = DXL_ERR_HW_ALERT` 表示馬達回報的原因。對外主碼為 `0x0301`，細碼為 19。
- 停機時直接嘗試關扭矩，再讀取該軸的硬體錯誤暫存器。測試中 `fault.hardwareStatusMask = 0x0040` 表示 bit 6 有效，`fault.hardwareStatus[6] = 0x04` 才是讀到的內容。這兩個值都不能取代 `stop.torqueOffMask`。

### 哪些欄位一起更新

| 問題 | 實作上的關係 |
|---|---|
| `HandStatus.errorCode` 與 `HandFaultRecord` 各記一件事嗎？ | 兩者描述同一筆首次致命故障。`fault` 保留來源、底層結果與診斷，`status.errorCode` 提供上位機可判讀的分類。`status` 還會隨流程更新狀態、警告和停機旗標。 |
| `HandStopRecord` 跟 `HandFaultRecord` 為何分開？ | `fault` 解釋為何要停，`stop` 記錄事後的命令和讀回結果。停機也會使用 DXL、改寫庫內最近一次診斷，因此鎖定當下必須先複製 `fault.dxlDiag`。 |
| 「第一筆」如何決定？ | `latch()` 只在來源有效且 `fault.source == HAND_FAULT_NONE` 時接受。先被前景鎖定者保留，可能與硬體事件的先後不同。後續拒絕覆寫原因，Alert 的硬體狀態則可在停機期間補查。 |

### 為何保留 pendingIrqFault

`pendingIrqFault` 和 `fault.source` 共用 `HandFaultSource` 型別，寫入者和有效時機不同。

- **中斷記錄待處理事件。** [CAN RX callback](Core/Src/main.c#L328) 遇到 FIFO 溢位、取幀失敗或軟體 RX 佇列放不下時，經 `App_OnCanRxFault(detail)` 先在 `app_can.health.faultDetail` 記錄[接收故障明細](#can-通訊狀態與故障明細)，再將 `pendingIrqFault` 設為 `HAND_FAULT_CAN_RX`，並停用 RX 通知。UART 中斷走另一條路，經 `DXL_OnUartError()` 累積到 `bus->uartError`。
- **前景正式鎖定。** [Hand_PollFaults()](My_Hand/hand_fault.c#L229) 先處理 `pendingIrqFault`，再處理 DXL 的 `uartError`，最後回傳 `fault.source != HAND_FAULT_NONE`。即使沒有新中斷，先前已鎖定的 Finger 或 DXL 故障也會讓它回傳 `true`。
- **分開的原因。** 若中斷直接先寫 `fault.source`，`latch()` 會認為已有故障而拒絕補齊 `errorCode`、`dxlDiag` 和 `STOPPING`。`pendingIrqFault` 宣告為 `volatile`，供前景讀取中斷更新的值。正式故障紀錄由前景統一寫入。目前 `pendingIrqFault` 是單一旗標，輪詢後不清除，沒有事件佇列或計數功能。

例如運算中發生 CAN RX 中斷，運算後的檢查就能阻止下一筆正常寫入。`Hand_PollFaults()` 也用於啟動時逐顆操作前、控制各階段、通訊復原和 CAN 收發之間。它不等待、不發停機封包，也無法代替每筆交易的回傳值檢查。

## 整手狀態與啟動

[HandRunState](My_Hand/hand_status.h#L8) 存在 `status.state`，表示整手目前所在階段。數字是 CAN 編碼，執行順序以實際轉移為準。

```text
開機 → INITIALIZING (4) → RUNNING (0) ⇄ DEGRADED (1)
           以上任一階段鎖定致命故障
                        ↓
                  STOPPING (2) → HALTED (3) → 排除原因後人工 Reset
```

| 值 | `status.state` | 何時進入、接著做什麼 |
|---:|---|---|
| 4 | `HAND_STATE_INITIALIZING` | `hand_control` 的明確初值。建立群組、檢查設定、初始化控制器、啟用扭矩並啟動 CAN 和計時器。 |
| 0 | `HAND_STATE_RUNNING` | `App_Init()` 完成，或復原後完整的讀取、運算、寫入及時限檢查均成功。可帶有歷史警告。 |
| 1 | `HAND_STATE_DEGRADED` | 控制讀取失敗但符合略過條件。保留上一筆輸出，暫緩分派 CAN 命令，等待復原。 |
| 2 | `HAND_STATE_STOPPING` | `latch()` 首次鎖定時立即設定。正常工作中止，停機指令可能尚未開始。 |
| 3 | `HAND_STATE_HALTED` | `Hand_StopOnFault()` 完成處置並打包結果。只輪詢故障診斷。即使馬達無法回覆也會到這裡，必須另查 `stop`。 |

### controlReady 到底保證了什麼

[啟動順序](My_App/app.c#L53) 中有兩次 `Hand_ReadInitialFeedback()`。判讀關鍵是讀取成功當下，是否**已確認九軸開啟扭矩**。

| 時點 | `torqueOnMask` | `controlReady` | `status.state` |
|---|---|---|---|
| `Hand_Prepare()` 結尾首次取得設定後回授 | 0 | false | INITIALIZING |
| `Hand_Enable()` 逐顆寫入並讀回 Torque Enable | 每確認一軸設一位，完成時 `0x01FF` | false | INITIALIZING |
| 等待 100 ms，第二次取得有效回授且無故障 | `0x01FF` | true | INITIALIZING |
| CAN 和計時器啟動成功 | `0x01FF` | true | RUNNING |
| 之後若故障停機，即使已讀回全部 Torque Off | 仍為 `0x01FF` | 仍為 true | HALTED |

[Hand_ReadInitialFeedback()](My_Hand/hand_xm430.c#L203) 設定 `controlReady` 時也記下 `dxlComm.lastValidFeedbackUs`。它代表系統曾完成上述啟動條件，供**讀取容錯資格**及**停機時能否先寫零電流**使用。第一輪正常寫入前 `dxlComm.previousAllowed` 仍為 false，尚不能略過讀取失敗。`torqueOnMask` 只累積啟用時的確認，停機另記 `stop.torqueOffMask`。判斷現在能否正常控制，先看 `status.state` 以及 `Hand_PollFaults()` 的結果。

## HandControlContext 欄位速查

[結構定義](My_Hand/hand_control.h#L34) 將一份整手控制資料分成下列用途。展開 `hand_control` 時，先依問題選定欄位，再看相應明細。

| 欄位 | 內容與更新時機 |
|---|---|
| `model` | 指向手型，`axes[i]` 將群組索引對到馬達 ID、手指及關節，`fingers[]` 保存各指控制狀態。 |
| `bus`、`group` | 板端 DXL Bus 及 `Hand_Attach()` 建立的馬達群組。`DXL_GetBusState()` 可查 `stopping`（底層收發停止處理中）、`recoveryRequired`（下一筆交易前需復原）、`uartError`。 |
| `readMode`、`sampleQuiet` | `Hand_Prepare()` 選定 `DXL_SYNC_READ` (1) 或 `DXL_FAST_SYNC_READ` (2)。`sampleQuiet` 指向不等待的 `Board_SampleBusQuiet()`，供運轉中觀察匯流排。 |
| `startupMotorId` | 逐顆檢查、設定及啟用時填入當前 ID，失敗時可能保留。整組操作通常為 0。ID 與陣列索引不同。 |
| `torqueOnMask`、`controlReady` | 啟用確認遮罩與啟用後回授就緒紀錄，見上表。 |
| `timing` | TIM6 排程、階段耗時、漏拍與完整週期數，見下表。 |
| `feedback` | 最近一次成功讀完整組的九軸原始值與換算值。讀取失敗時保留舊值，檢查 `dxlComm.lastValidFeedbackUs` 判斷時效。 |
| `readDiag`、`writeDiag` | 初始讀取會填 `readDiag`。正常控制每次接下新週期先清空兩者，再各自於讀寫後複製 DXL 診斷。未執行的階段也會看到 0。 |
| `dxlComm` | [HandDxlCommHealth](My_Hand/hand_fault.h#L52) 記錄 DXL 回授讀取錯誤、最近有效回授、上次輸出、安靜時間與復原進度。 |
| `pendingIrqFault` | 中斷交給前景的待處理來源。目前正常值 `HAND_FAULT_NONE`，CAN 接收異常時為 `HAND_FAULT_CAN_RX`。 |
| `fault` | `HandFaultRecord` 保存首筆致命原因、單指或 DXL 細節，必要時補查硬體 Alert。 |
| `stop` | `HandStopRecord` 保存停機嘗試、送出與逐軸確認。 |
| `status` | `HandStatus` 對外摘要。`state` 表示運行階段，`errorCode` 表示致命分類，`dxlDetail` 表示底層結果，`warningFlags` 累積警告，`stopFlags` 摘要停機結果。後兩者都可同時設多個位元。 |

### 時間與單輪結果

[Hand_Tick() 與 Hand_Step()](My_Hand/hand_control.c#L23) 使用微秒時間。正常週期 **1700 µs**，從 `scheduledUs` 算起，讀取須在 **850 µs** 前完成、運算在 **1450 µs** 前完成、寫入在 **1630 µs** 前完成，保留 70 µs。復原輪可能依回授及輸出剩餘時限再縮短。達到截止時間即逾期。

| `timing` 欄位 | 判讀方式 |
|---|---|
| `sequence`、`scheduledUs` | TIM6 發布的排程序號與預定時間。若多個週期合併，序號可一次增加多個。 |
| `consumed`、`missed`、`completed` | 前景已接手的序號、漏掉的週期總數、完整成功次數。`sequence != consumed` 表示有工作，差值大於 1 會記漏拍並鎖定故障。略過也會消耗序號。 |
| `latenessUs`、`readUs`、`computeUs`、`writeUs` | 開始時相對排程的延遲，以及各階段耗時。新週期先將三段耗時清零，提早退出時後段可能未執行。 |
| `elapsedUs`、`maxElapsedUs` | 本輪最近一次記錄時相對排程的耗時。最大值在走到寫入後才更新，早退不一定列入。 |

`HandStepResult` 是單次函式回傳值，與整手的 `status.state` 分開解讀。

| 值 | `Hand_Step()` 回傳 | 後續動作 |
|---:|---|---|
| 0 | `HAND_STEP_IDLE` | 無到期工作。App 通常先檢查 `Hand_IsControlDue()`。 |
| 1 | `HAND_STEP_OK` | 完成讀取、運算、寫入與檢查，更新輸出紀錄。 |
| 2 | `HAND_STEP_SKIPPED` | 可容忍的讀取失敗，本輪不算、不寫，進入復原觀察。 |
| 3 | `HAND_STEP_FATAL` | 致命故障已鎖定，交給 App 停機。 |

## 讀取失敗的兩條路

以 `DXL_ERR_CRC` 為例，馬達庫回報的是**這筆交易失敗**。能否沿用上一筆命令，由 [Hand_OnReadError()](My_Hand/hand_fault.c#L167) 判斷。這條路只適用於 `Hand_Step()` 的回授讀取。開機試讀、初始回授和正常寫入失敗各走自己的致命處理。

### 從一次 CRC 到復原或停機

1. **先留下證據。** `Hand_ReadFeedback()` 整組成功才更新 `feedback`。失敗時 `Hand_Step()` 取回 `readDiag`，`Hand_OnReadError()` 複製到 `dxlComm.lastErrorDiag`，記錄時間、累計次數、連續次數、窗口次數與對應警告。一筆群組交易算一次。
2. **決定能否略過。** 先查已鎖定故障與中斷，再檢查有沒有新一拍到期。通過下表資格和各項時限才設 `dxlComm.recoveryPending = true`、切到 `DEGRADED` 並立即取樣。這一輪不更新控制器、不補送舊命令，馬達可能繼續沿用上一個目標。
3. **等待下一拍。** `App_Poll()` 在空檔反覆呼叫 [Hand_ObserveRecovery()](My_Hand/hand_fault.c#L130)。[Board_SampleBusQuiet()](Core/Src/main.c#L276) 單次檢查 UART、DMA、殘留資料和傳送完成狀態。發現活動即重計安靜時間。期間若回授或輸出過舊，直接鎖定 `0x0203`。
4. **復原 Bus，再讀新資料。** 下一拍 [Hand_RecoverFeedback()](My_Hand/hand_fault.c#L148) 最後取樣，安靜時間足夠且模式允許才呼叫 `DXL_RecoverBus()`。條件不足或復原失敗會鎖定 `0x0204`。成功只清 `dxlComm.recoveryPending`，此時整手仍處於 `DEGRADED`。
5. **完整成功才算恢復。** 新回授成功時 `dxlComm.consecutiveErrors` 尚未歸零，[Hand_Compute()](My_Hand/hand_control.c#L139) 使用 `Hand_ApplyRecoveredFeedback()`，以實際 `sampleUs` 計算差分並重新同步觀測器。寫入成功且通過時限檢查後，清連續次數、增加 `recoveryCount`、設定恢復警告並回到 `RUNNING`。若又讀失敗，重新判斷資格及上限。

### 容錯條件與實際門檻

以下是 [hand_policy.h](My_Hand/hand_policy.h) 未覆寫的預設值。測試組態可覆寫，數值是軟體判斷門檻，尚需機構實測。參見 [XM430 容錯與停機驗收](tests/XM430_faults.md)。

| 判斷 | 條件與觸發結果 |
|---|---|
| 錯誤類型 | `HAND_DXL_ALLOW_TIMEOUT = 0`，只允許 CRC 進入容錯判斷。設為 1 才另允許 RX Timeout。CRC 必須早於讀取截止，Fast 模式另要求 `rxBytes == minRxBytes`。 |
| 上一輪與當前狀態 | 必須 `controlReady` 和 `dxlComm.previousAllowed` 皆為 true，且當前三指模式均允許。`HAND_DXL_MODE_MASK = 7`，位元值 1、2、4 分別允許 Idle、位置、力控制。設成 0 關閉容錯。 |
| 上次正常輸出 | `HAND_DXL_MAX_HOLD_MA = 500`。九軸量化前命令的最大絕對值須 ≤ 500 mA。此值只管能否暫時沿用前次命令，與馬達 Current Limit 分開。 |
| 收發狀態 | 必須已註冊 `sampleQuiet`，`readDiag.rxStopResult == DXL_OK`、`readDiag.uartError == 0` 且 Bus 標有 `recoveryRequired`。上述資格不符時走 `Hand_Fail(h, HAND_FAULT_READ, rc)` 的錯誤對應。 |
| 次數 | `HAND_DXL_MAX_CONSECUTIVE_ERRORS = 2`，連續第 3 次超限。`HAND_DXL_WINDOW_MS = 1000`、`HAND_DXL_MAX_WINDOW_ERRORS = 4`，最近 1 秒第 5 次超限，滿 1 秒的舊紀錄先移除。若同時超限，先判連續次數。 |
| 時效 | `HAND_DXL_MAX_STALE_US = 4300`。容錯期間距最近有效回授或正常寫入完成任一達 4300 µs 即過舊。每輪 1700 µs，略過兩輪後的理想回授間隔約 5100 µs，因此可能在第 3 次錯誤前先停機。 |
| 復原 | `HAND_DXL_QUIET_US = 300`。下一輪復原前須已連續觀察到至少 300 µs 安靜。控制中不會使用停機時的 6 ms 等待。 |

### DXL 回授錯誤與復原紀錄

`hand_control.dxlComm` 只追蹤馬達回授與復原。CAN 收發異常不會增加 `dxlComm.totalReadErrors` 或設定 `dxlComm.recoveryPending`。CAN 告警請查 `status.warningFlags`，致命故障請查 `fault.source` 與 `status.errorCode`。

| `dxlComm` 欄位 | 更新時機與意義 |
|---|---|
| `totalReadErrors`、`crcErrors`、`timeoutErrors`、`frameErrors` | 控制讀取失敗總數，以及 CRC、RX Timeout、Header 或 Length 三類計數。其他錯誤也計入總數。 |
| `lastErrorDiag`、`lastErrorUs` | 最近一次控制讀取失敗的診斷與完成時間，成功後仍保留。 |
| `consecutiveErrors`、`windowErrors` | 尚未完成一整輪成功控制的連續失敗數、滑動窗口內失敗數。成功只歸零前者。 |
| `window[]`、`oldest` | 錯誤時間戳環形陣列及最舊有效項索引。讀取失敗與記錄有效回授時都會淘汰過期項目。 |
| `lastValidFeedbackUs`、`lastOutputUs` | 上次有效回授時間、上次正常電流寫入完成時間。兩者分別限制資料及舊命令可維持多久。 |
| `previousPeakMa`、`previousAllowed` | 完整成功後記錄最大絕對命令電流，以及當時模式和電流是否符合略過資格。 |
| `recoveryPending`、`quietObserved` | 前者表示正等待匯流排復原，後者表示已觀察到本段安靜的起點。`recoveryPending` 可能在整輪成功前先清掉，致命退出也不保證清掉。 |
| `lastActivityUs`、`quietSinceUs`、`quietUs` | 最近一次不安靜的時刻、本段開始安靜的時刻、目前累計安靜長度。未安靜時 `quietUs` 歸零。 |
| `sampleUs`、`maxSampleUs` | 相鄰有效回授完成時間差、已至少完成一輪後記錄的最大間隔。 |
| `recoveryCount`、`lastRecoverySampleUs`、`lastRecoveryOutputGapUs` | 成功恢復的完整輪數，以及最近一次復原輪的回授與輸出間隔。一次復原可涵蓋多次讀取失敗。 |

`Us` 欄位以微秒為單位。時間差採 32 位無號減法，計時器回捲時仍依差值判讀。

## 故障來源與錯誤碼

先看 [HandFaultRecord](My_Hand/hand_fault.h#L27) 的 `source` 判斷是哪個階段提交故障，再看 [HandStatus](My_Hand/hand_status.h) 的 `errorCode` 判斷對外分類。兩者沒有固定的一對一關係。以 `HAND_FAULT_WRITE` 為例，傳送逾時通常報 `0x0205`，命令電流超限報 `0x0302`，控制截止時間超限則報 `0x0401`。

### 首次故障記錄

| `fault` 欄位 | 要回答的問題 |
|---|---|
| `source` | 哪個階段首先鎖定致命故障？`HAND_FAULT_NONE` 表示尚無。 |
| `dxlResult` | 鎖定時提交的 `DXL_Result`。CAN、計時器、單指故障可為 `DXL_OK`。排程逾期也可由上層指定 `DXL_ERR_DEADLINE`。 |
| `dxlDiag` | 鎖定時庫內最近一筆 DXL 診斷，加上當時 Bus 的 UART 錯誤位元。`dxlDiag.result` 可能與 `dxlResult` 不同，例如運算逾時前最近的馬達交易仍然成功。 |
| `fingerResult`、`fingerIndex` | 單指控制失敗才有效。`fingerResult != FINGER_OK` 時，索引 0、1、2 依序為拇指、食指、中指。不可從預設 0 推斷拇指出錯。 |
| `hardwareStatusMask`、`hardwareStatus[i]` | 停扭矩嘗試後，對原先回報 Alert 的軸讀 Hardware Error Status。只有 bit i 為 1 才代表該軸讀取成功，未設位時陣列值 0 無法證明無故障。 |

### 來源與一般對應

`HandFaultSource` 的數字依 [hand_fault.h](My_Hand/hand_fault.h#L9) 目前的 C 列舉順序，供除錯器辨認。CAN 傳的是右欄所列的 `HandErrorCode`。下表先列 [error_code()](My_Hand/hand_fault.c#L14) 的一般對應，特殊條件接在下表之後。

| 內部值 | `fault.source` | `status.errorCode` 與名稱 | 常見觸發時機 |
|---:|---|---|---|
| 0 | `HAND_FAULT_NONE` | `0x0000` `HAND_ERROR_NONE` | 尚未鎖定致命故障。初始化中與可復原的 DEGRADED 也可以是 0。 |
| 1 | `HAND_FAULT_INIT` | `0x0101` `HAND_ERROR_SERVO_INIT` | 建立 Bus、Device、Group 失敗，群組不符，Ping、型號或支援性檢查失敗，設定前的九軸試讀失敗。 |
| 2 | `HAND_FAULT_CONFIG` | `0x0102` `HAND_ERROR_SERVO_CONFIG` | 啟動檢查回報 `DXL_ERR_DEVICE`，例如不允許的帶扭矩狀態，或設定工作模式、回傳延遲、零目標與驗證失敗。 |
| 3 | `HAND_FAULT_ENABLE` | `0x0103` `HAND_ERROR_SERVO_ENABLE` | 逐顆開啟 Torque Enable，寫入或讀回確認失敗。 |
| 4 | `HAND_FAULT_SCHEDULE` | `0x0401` `HAND_ERROR_CONTROL_DEADLINE` | 漏拍、開始時讀取時間已不足，或處理讀取失敗時下一拍已到。 |
| 5 | `HAND_FAULT_READ` | `0x0206` `HAND_ERROR_SERVO_READ` | `Hand_ReadInitialFeedback()` 失敗、正常讀取不符合略過資格，或 `Hand_PollFaults()` 發現 UART 錯誤。 |
| 6 | `HAND_FAULT_COMPUTE` | `0x0402` `HAND_ERROR_CONTROL_INVALID` | 單指控制模式無效或力投影計算失敗。 |
| 7 | `HAND_FAULT_WRITE` | `0x0205` `HAND_ERROR_SERVO_WRITE` | 正常週期送出九軸目標電流失敗，直接鎖定，沒有讀取容錯。 |
| 8 | `HAND_FAULT_CAN_RX` | `0x0501` `HAND_ERROR_CAN_RX` | CAN RX FIFO 溢位、取幀失敗、接收佇列已滿。 |
| 9 | `HAND_FAULT_CAN_TX` | `0x0502` `HAND_ERROR_CAN_TX` | `Board_Send()` 失敗，或有待送資料卻持續 100 ms 無法提交 Mailbox。 |
| 10 | `HAND_FAULT_CAN_START` | `0x0504` `HAND_ERROR_CAN_START` | 設定 CAN Filter、啟動 CAN 或啟用 RX 通知失敗。 |
| 11 | `HAND_FAULT_CAN_BUS_OFF` | `0x0503` `HAND_ERROR_CAN_BUS_OFF` | `App_Poll()` 檢查到 CAN Bus-off。 |
| 12 | `HAND_FAULT_TIMER` | `0x0403` `HAND_ERROR_TIMER` | `Board_StartTimers()` 失敗，包括 TIM6 週期不符或相關計時器啟動失敗。 |

### 會改變對外分類的條件

| `status.errorCode` 與名稱 | 觸發條件 | `fault.source` 與結果 |
|---|---|---|
| `0x0301` `HAND_ERROR_SERVO_ALERT` | `Hand_Fail()` 收到 `DXL_ERR_HW_ALERT` | 保留原來源，優先報硬體 Alert。查 `deviceError[]` 及 `hardwareStatusMask`。 |
| `0x0302` `HAND_ERROR_CURRENT_LIMIT` | `Hand_Fail()` 收到 `DXL_ERR_LIMIT` | 保留原來源，如 Current Limit 未知或命令超出可接受範圍。與 500 mA 容錯門檻無關。 |
| `0x0401` `HAND_ERROR_CONTROL_DEADLINE` | `Hand_Fail()` 收到 `DXL_ERR_DEADLINE` 且來源為 SCHEDULE、READ、COMPUTE 或 WRITE | `fault.source` 指出逾期的階段。INIT、CONFIG、ENABLE 的 Deadline 仍按各自類別。 |
| `0x0201` `HAND_ERROR_DXL_CONSECUTIVE` | 符合略過資格，但連續失敗數超限 | READ，保留本次讀取錯誤。 |
| `0x0202` `HAND_ERROR_DXL_FREQUENT` | 連續次數未超限，但滑動窗口內錯誤過多 | READ，保留本次讀取錯誤。 |
| `0x0203` `HAND_ERROR_DXL_STALE` | 觀察復原或接受新回授時，回授或舊輸出已過期 | READ，取 `dxlComm.lastErrorDiag.result`。因此主碼可表示過舊，細碼仍為 CRC。 |
| `0x0204` `HAND_ERROR_DXL_RECOVERY` | 安靜不足、模式不允許或 `DXL_RecoverBus()` 失敗 | READ，條件不符為 `DXL_ERR_RECOVERY`，有呼叫復原則取其失敗結果。 |

後四個通訊分類由 [hand_fault.c](My_Hand/hand_fault.c#L119) 直接呼叫 `latch()` 指定，會保留指定分類。例如復原函式回傳 `DXL_ERR_DEADLINE` 時，主碼是 `0x0204`，細碼為 20。

### Finger 的回傳值

[FingerResult](My_Finger/finger_runtime.h#L13) 是單指控制函式的結果。三種正常模式為 `FINGER_IDLE = 0`、`FINGER_POS_CTRL = 1`、`FINGER_FORCE_CTRL = 2`，模式值與以下結果碼各自獨立。

| 值 | `fault.fingerResult` | 觸發時機 |
|---:|---|---|
| 0 | `FINGER_OK` | 未記錄單指控制錯誤。其他來源仍可能造成整手停機。 |
| 1 | `FINGER_INVALID_MODE` | `Finger_UpdateControl()` 遇到無對應分支的 `control_mode`。 |
| 2 | `FINGER_PROJECTION_FAILED` | 力控的 [computeProjF_4x3_FR()](My_Finger/finger_control.c#L11) 失敗，例如關節數非 3、接觸分量非 3～6、行列式非正或非有限、倒數非有限。 |

後兩者都對應 `HAND_FAULT_COMPUTE` 和 `0x0402`。要區分是哪一指、哪一種錯誤，讀 `fault.fingerIndex` 及 `fault.fingerResult`。

## DXL 診斷與詳細碼

[detail_code()](My_Hand/hand_fault.c#L38) 將 `fault.dxlResult` 轉成穩定的 `status.dxlDetail`。下表列出全部映射，含底層解析中的中間結果。診斷時先看主碼，再用細碼縮小範圍。`0x0402` 的 CAN B5 有[特殊編碼](#can-封包判讀)。

| 值 | `HandDetailCode` | `DXL_Result` | 意義或出現時機 |
|---:|---|---|---|
| 0 | `HAND_DETAIL_NONE` | `DXL_OK` | 未附帶 DXL 失敗原因。仍須看整手主碼。 |
| 1 | `HAND_DETAIL_DXL_MORE` | `DXL_MORE` | 封包尚未收齊，解析器需要更多資料。 |
| 2 | `HAND_DETAIL_DXL_INVALID_PARAM` | `DXL_ERR_INVALID_PARAM` | 參數、物件、長度或群組配置不合法。 |
| 3 | `HAND_DETAIL_DXL_BUSY` | `DXL_ERR_BUSY` | Bus、資源或 HAL 正忙。 |
| 4 | `HAND_DETAIL_DXL_TX_START` | `DXL_ERR_TX_START` | 傳送啟動失敗。 |
| 5 | `HAND_DETAIL_DXL_TX_TIMEOUT` | `DXL_ERR_TX_TIMEOUT` | 已啟動傳送，等待完成逾時。 |
| 6 | `HAND_DETAIL_DXL_RX_START` | `DXL_ERR_RX_START` | 接收 DMA 啟動失敗。 |
| 7 | `HAND_DETAIL_DXL_RX_TIMEOUT` | `DXL_ERR_RX_TIMEOUT` | 等待有效回覆逾時。 |
| 8 | `HAND_DETAIL_DXL_UART` | `DXL_ERR_UART` | UART 或其錯誤回呼回報異常，查 `uartError`。 |
| 9 | `HAND_DETAIL_DXL_DMA` | `DXL_ERR_DMA` | DMA 接收狀態或資料計數異常。 |
| 10 | `HAND_DETAIL_DXL_DMA_STOP` | `DXL_ERR_DMA_STOP` | 停止或取消 DMA 未成功，另查 `rxStopResult`。 |
| 11 | `HAND_DETAIL_DXL_HEADER` | `DXL_ERR_HEADER` | 封包標頭錯誤。 |
| 12 | `HAND_DETAIL_DXL_LENGTH` | `DXL_ERR_LENGTH` | 封包長度、資料寬度或接收量不符。 |
| 13 | `HAND_DETAIL_DXL_CRC` | `DXL_ERR_CRC` | CRC 驗證失敗。 |
| 14 | `HAND_DETAIL_DXL_ID` | `DXL_ERR_ID` | ID 超出範圍或回覆 ID 不符。 |
| 15 | `HAND_DETAIL_DXL_DUPLICATE_ID` | `DXL_ERR_DUPLICATE_ID` | 註冊、組群或回覆出現重複 ID。 |
| 16 | `HAND_DETAIL_DXL_BUFFER_FULL` | `DXL_ERR_BUFFER_FULL` | 裝置表或封包緩衝容量不足。 |
| 17 | `HAND_DETAIL_DXL_INSTRUCTION` | `DXL_ERR_INSTRUCTION` | 回覆指令欄位不符預期。 |
| 18 | `HAND_DETAIL_DXL_DEVICE` | `DXL_ERR_DEVICE` | 裝置回報錯誤，或上層發現設定、讀回值不符。 |
| 19 | `HAND_DETAIL_DXL_HW_ALERT` | `DXL_ERR_HW_ALERT` | 回覆含硬體 Alert，且該操作不允許 Alert。 |
| 20 | `HAND_DETAIL_DXL_DEADLINE` | `DXL_ERR_DEADLINE` | 截止時間已到或剩餘時間不足。 |
| 21 | `HAND_DETAIL_DXL_RECOVERY` | `DXL_ERR_RECOVERY` | Bus 尚需復原，或復原條件不成立。 |
| 22 | `HAND_DETAIL_DXL_UNSUPPORTED` | `DXL_ERR_UNSUPPORTED` | 型號、韌體、功能或回覆設定不支援該操作。 |
| 23 | `HAND_DETAIL_DXL_LIMIT` | `DXL_ERR_LIMIT` | 限制值未知、非有限數值或數值超出範圍。 |
| 255 | `HAND_DETAIL_UNKNOWN` | 未映射值 | `detail_code()` 找不到對應項。 |

### 如何挑選 DXL_Diag

看本輪用 `readDiag` 或 `writeDiag`，追最後一次控制讀取失敗用 `dxlComm.lastErrorDiag`，追首次致命故障當下用 `fault.dxlDiag`。停機後直接讀取庫的 `DXL_GetLastDiag()` 可能只剩停機交易。

| 欄位 | 意義 |
|---|---|
| `result`、`mode` | 庫保存的交易結果和讀取模式。單顆讀取為 `DXL_READ` (0)，群組模式見 `readMode`。 |
| `expectedMask`、`receivedMask` | 預期與已接受回覆的位置。Fast 群讀失敗會清除 `receivedMask`，不能據此推斷九顆都失聯。 |
| `deviceError[i]` | 狀態封包的 Error byte。低 7 位表示裝置錯誤，bit 7 為 Alert。單顆啟動交易看槽 0 並對照 `startupMotorId`，群組交易依成員順序。 |
| `uartError` | [HAL UART 錯誤位元](Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_uart.h#L256) 可相加。`0x01` 同位、`0x02` 雜訊、`0x04` 幀格式、`0x08` 溢位、`0x10` DMA。與 `dxlDetail = 8` 屬於不同編碼。 |
| `txBytes`、`rxBytes`、`minRxBytes` | 傳送量、收到的位元組數、預期回覆長度下限。Fast CRC 是否可略過還會比較後兩者。 |
| `txUs`、`elapsedUs` | 庫記錄的傳送階段及交易耗時，單位 µs。與整輪 `timing.elapsedUs` 的起點不同。 |
| `rxStopResult` | 接收清理結果。即使主結果為 CRC，仍可能同時有停收失敗，因而禁止略過。 |
| `consecutiveFailures` | 庫追蹤群組讀取的連續失敗數，群讀成功即可清零。整手的 `dxlComm.consecutiveErrors` 要等完整控制輪成功才清零。 |

## CAN 通訊狀態與故障明細

在 Watch 展開 [`app_can.health`](My_App/app_can_health.h)。先看 `hand_control.status.errorCode` 判斷整手停機原因，再看 `app_can.health.faultDetail` 區分同一錯誤碼下的原因。若只出現警告，可從兩個計數器判斷發生次數。

| `AppCanHealth` 欄位 | 意義與更新時機 |
|---|---|
| `started` | 一般 CAN 或停機後的診斷 CAN 啟動成功。即使為 true，仍可能處於 Bus-off，需另查 `Board_CanBusOff()`。 |
| `faultEventPending` | 停機後等待嘗試傳送 ID 100。Bus-off 或 Mailbox 暫滿時保留，呼叫 `Board_Send()` 前清除。清除不保證對方已收到。 |
| `txWaiting` | 前景檢查時一般 TX 佇列仍有待送幀，開始或繼續計時。每次成功提交一幀就結束該段等待，若仍有待送幀則重新計時。 |
| `txWaitStartUs` | 該段等待的起點，單位 µs。只在 `txWaiting` 為 true 時有意義。停機後不再更新一般 TX 的等待狀態。 |
| `txDropCount` | Ping 回覆或訂閱回報無法加入一般 TX 佇列的幀數。一次回報若有三幀入列失敗就加三。Mailbox 暫滿或 `Board_Send()` 失敗不計入。 |
| `invalidFrameCount` | 一般命令 ID 0～15 的 DLC 過短、超過 8，或 Ping 的 DLC 不是 0 或 8 時，逐幀累加。被過濾的延伸幀、遠端幀及未知 ID 不計入。 |
| `faultDetail` | RX 中斷先記下明細，再通知前景。前景也會檢查 FIFO 溢位及一般 TX 故障。進入停機時只保留與首次鎖定故障相符的明細。 |

| 值 | `AppCanFaultDetail` | 觸發條件 | 整手錯誤碼 |
|---|---|---|---|
| 0 | `CAN_DETAIL_NONE` | 沒有 RX／TX 明細。Bus-off 與啟動失敗各有獨立錯誤碼。 | 無故障或其他錯誤，例如 `0x0503`、`0x0504` |
| 1 | `CAN_DETAIL_RX_FIFO_OVERRUN` | RX 中斷或前景讀到硬體 FIFO0 溢位旗標。 | `0x0501` |
| 2 | `CAN_DETAIL_RX_QUEUE_FULL` | 已取出硬體幀，但軟體 RX 佇列已滿。 | `0x0501` |
| 3 | `CAN_DETAIL_RX_READ_FAILED` | 一般 RX 中斷呼叫 `HAL_CAN_GetRxMessage()` 失敗。 | `0x0501` |
| 4 | `CAN_DETAIL_TX_SUBMIT_FAILED` | 一般 TX 取出待送幀後，`Board_Send()` 回傳失敗。 | `0x0502` |
| 5 | `CAN_DETAIL_TX_STALLED` | 一般 TX 仍有待送幀，前景檢查到連續至少 100 ms 未成功提交任何一幀。 | `0x0502` |

**例如 TX 佇列滿時**，新回報入列失敗會累加 `txDropCount` 並設定 `HAND_WARN_CAN_TX_DROP`。若既有資料仍能持續送出，機器手可以繼續運作。若一直沒有進展，達到 100 ms 門檻才會因 `CAN_DETAIL_TX_STALLED` 停機。直接提交失敗則立即觸發 `CAN_DETAIL_TX_SUBMIT_FAILED`。

[AppCan_Init()](My_App/app_can.c#L6) 將七個欄位歸零。兩個計數器到 `UINT32_MAX` 即停止累加，ID 15 的 B0 bit 7 只清除整手警告，保留累計值。停機後的 [fault_poll()](#fault_poll-在停機後做什麼) 不再更新這兩個計數器或改寫故障明細。明細只保存在 RAM，ID 100／101 仍使用原本的 8 bytes，CAN RX／TX 故障的 B5 維持 0。

## 整手與關節警告

`status.warningFlags` 以位元累積事件。警告可和致命錯誤同時存在，也可能在恢復正常後保留。只看警告無法判斷目前是否停機。

| 遮罩 | 整手警告 | 設定時機 |
|---|---|---|
| `0x01` | `HAND_WARN_DXL_CRC` | 控制讀取收到 CRC 錯誤。 |
| `0x02` | `HAND_WARN_DXL_RX_TIMEOUT` | 控制讀取接收逾時，即使本組態不允許略過也會記錄。 |
| `0x04` | `HAND_WARN_DXL_FRAME` | 控制讀取回報 Header 或 Length 錯誤。 |
| `0x08` | `HAND_WARN_DXL_RECOVERED` | 略過後首次完成一整輪有效控制。 |
| `0x10` | `HAND_WARN_CAN_TX_DROP` | Ping 回覆或訂閱回報無法加入 TX 佇列。持續無法送出另有 TX 停機條件。 |
| `0x20` | `HAND_WARN_CAN_INVALID` | [AppCan_ProcessFrame()](My_App/app_can.c#L31) 發現已處理 ID 的 DLC 不符。ID 大於 15 直接忽略。 |
| `0x40` | `HAND_WARN_BUTTON` | 前景首次觀察到 PA0 按鍵。只記錄一次，不觸發停機。 |

[單指程式](My_Finger/finger_runtime.c#L71) 另有 `model->fingers[i]->controller.warning_code[j]`，每個關節獨立累積，不會自動併入整手警告或呼叫 `latch()`。

| 遮罩 | 關節警告 | 設定時機 |
|---|---|---|
| `0x01` | `WARNING_TRAJECTORY_QUEUE_FULL` | 軌跡點加入佇列失敗。 |
| `0x02` | `WARNING_NO_TRAJ_IN_QUEUE` | 進入位置模式或啟用軌跡時，無法取得第一段。 |
| `0x04` | `WARNING_TRAJ_ABORTED` | 位置控制的軌跡進度介於 0.01 與 0.9999 之間，且佇列已停用。 |

正常處理 CAN 命令時，**ID 15 的 B0** 可組合多個位元。bit 7 清除整手 `warningFlags`，bit 0～2 清除所選手指的關節警告並將該指各關節軌跡進度歸零。這不會清除 `fault`、`stop`、通訊次數或時限。`HALTED` 期間不處理 ID 15。

## 停機流程與確認結果

[halt_on_fault()](My_App/app.c#L223) 先呼叫 [Board_StopIO()](Core/Src/main.c#L266)，停用 TIM6、TIM7 排程中斷與一般 CAN 接收通知，取消待送 Mailbox，保留 DXL 計時與 UART、DMA 中斷。接著 [Hand_StopOnFault()](My_Hand/hand_fault.c#L248) 執行 [Hand_TryStopMotors()](My_Hand/hand_xm430.c#L286)，最後計算 `status.stopFlags` 並設為 `HALTED`。

1. **檢查能否操作。** 群組未建滿九軸、已嘗試過或沒有故障時，`Hand_TryStopMotors()` 直接返回。其餘先設 `stop.attempted`。若 Bus 要求復原或有 UART 錯誤，[bus_ready()](My_Hand/hand_xm430.c#L224) 才呼叫 `Board_BusQuiet()`，單次最多等 15 ms，需連續安靜 6 ms 再執行 `DXL_RecoverBus()`。若無法復原，後續命令可能根本沒有送出。
2. **判斷是否先寫零電流。** 需要 `controlReady`、`torqueOnMask == HAND_ALL_AXES`、原故障及診斷均無 Alert，且 `fault.dxlResult` 非 `DXL_ERR_DEVICE`、`DXL_ERR_UNSUPPORTED`。條件不符直接走關扭矩，`fallbackUsed` 維持 false。
3. **逐軸確認零目標。** [try_zero_current()](My_Hand/hand_xm430.c#L261) 群寫 0 mA，逐軸讀回 Goal Current。讀到非零時對該軸補寫並再讀。全數確認便結束，扭矩可維持啟用。若寫入、讀回或驗證失敗，保留已確認位元，設 `fallbackUsed` 後嘗試關扭矩。
4. **關扭矩並確認。** 群寫 Torque Enable = false。若群寫回報不支援，會再辨識並嘗試處理支援的 XM430 子群。逐軸讀回仍啟用或讀取失敗時，視 Bus 狀態嘗試單顆關閉並再讀。最後對有 Alert 的軸補查 `fault.hardwareStatus[]`。

### HandStopRecord 如何轉成 stopFlags

[stop_flags()](My_Hand/hand_fault.c#L239) 只將部分資訊放進 CAN。Sync Write 沒有逐顆 ACK，因此「已嘗試」、「傳送完成」和「已讀回」必須分開看。

| `stop` 欄位 | 何時有效 | `status.stopFlags` 對應 |
|---|---|---|
| `attempted` | 已進入馬達停機處理，Bus 仍可能無法使用。 | 無單獨位元 |
| `zeroCurrentAttempted` | 開始嘗試寫整組零命令。 | `0x0200` `HAND_STOP_ZERO_ATTEMPTED` |
| `zeroCurrentWriteResult` | 零電流群寫的 `DXL_Result`。只有上欄為 true 才可解讀，預設的 0 不能證明成功。 | 無單獨位元 |
| `zeroCurrentSent` | 群寫回傳 `DXL_OK`。 | `0x0400` `HAND_STOP_ZERO_SENT` |
| `zeroCurrentMask` | bit i 表示該軸 Goal Current 已讀回 0。部分結果只留在 RAM。 | 全九軸皆確認才設 `0x0800` `HAND_STOP_ZERO_CONFIRMED` |
| `fallbackUsed` | 曾嘗試零電流但未完整確認，轉向關扭矩。 | `0x1000` `HAND_STOP_FALLBACK_USED` |
| `torqueOffSent` | 全組關扭矩群寫完成。部分群組或單顆成功仍可為 false。 | 無單獨位元 |
| `torqueOffMask` | bit i 表示讀回該軸 Torque Enable 已關閉。 | bit 0～8 原樣保留，`0x01FF` `HAND_STOP_TORQUE_OFF_MASK` |

[08 手型軸表](My_Hand/hand_model_08.c#L14) 的 bit 0～2 為拇指 ID 1～3，bit 3～5 為食指 ID 4～6，bit 6～8 為中指 ID 7～9。例如 `torqueOffMask = 0x01F7` 缺 bit 3，代表尚未確認食指第一軸 ID 4 的扭矩狀態。未確認可能是讀取失敗，無法據此判定該軸仍啟用。

**判讀停機完成度時，先查 bit 11，再查低九位。** `0x0E00` 表示九軸零目標均已讀回。`0x01FF` 表示直接走關扭矩流程且九軸都已確認。若 bit 11 未設且低九位不齊，韌體沒有確認任一整組結果。`HALTED` 只代表軟體停止正常控制，零目標讀回也無法證明實際電流或機構速度為零。

## CAN 封包判讀

[AppCan_EncodeStatus()](My_App/app_can_codec.c#L105) 使用 8 bytes，多位元組欄位低位在前。ID **100** 是停機處置後的單次事件傳送嘗試，ID **101** 回覆 ID **0** 的 Ping（DLC 0 或 8）。[fault_poll()](My_App/app.c#L35) 只處理故障事件與 Ping。若 CAN 無法啟動、Bus-off 或傳送失敗，可能收不到事件。轉換中的 `STOPPING`、`DEGRADED` 也未必能被即時查到。

| 位置 | 內容 |
|---|---|
| B0 | `status.state` |
| B1～2 | `status.errorCode` |
| B3～4 | `status.warningFlags` |
| B5 | 一般為 `status.dxlDetail`。若 `errorCode == 0x0402`，為相容舊協定固定填 2，即使 Finger 故障在記憶體中是 `HAND_DETAIL_NONE`。 |
| B6～7 | `status.stopFlags` |

### 用三筆封包驗證判讀

以下為依編碼規則組合的範例，假設沒有其他警告。

| 8 bytes（十六進位） | 判讀 |
|---|---|
| `00 00 00 09 00 00 00 00` | 已回到 RUNNING，主碼為 0。`0x09` 表示曾發生 CRC 並完成復原。查 `dxlComm.lastErrorDiag` 看原始失敗。 |
| `03 02 04 00 00 02 FF 17` | 回到開頭食指案例。`0x0402` 為控制無效，B5 固定為 2。`0x17FF` 表示嘗試並送出零命令、未完整確認零目標、轉入備援後九軸均確認關閉扭矩。只能從 `fault` 得知失敗的手指與原因。 |
| `03 06 02 02 00 07 00 0E` | 正常控制期間 RX Timeout 不允許略過。`0x0206` 為讀取失敗，`0x02` 為逾時警告，細碼 7。`0x0E00` 顯示零目標已全數讀回，未回報 Torque Off 確認。 |

訂閱回報另見 [ID 102 與 103 編碼](My_App/app_can_codec.c#L122)。ID 102 的 B4 是該指哪些關節有警告，B5～6 是整手警告，B7 是整手狀態。ID 103 的 B6～7 才是指定關節的 `warning_code[j]`。

進一步查證可從 [控制與停機測試](tests/test_control.c)、[容錯與單指錯誤測試](tests/test_recovery.c)、[App 啟動及故障診斷測試](tests/test_app.c) 追到具體斷言。測試組態與執行方法見 [測試說明](tests/README.md)。
