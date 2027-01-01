# Hand_driver_v2 九軸機器手韌體

STM32F407 透過 CAN 接收手指命令，透過 USART6 操作九顆 XM430。馬達使用電流模式。位控與力控由 STM32 計算，可以逐指切換。一般修改從下表對應的模組開始。[測試與除錯指南](tests/README.md) 整理建置、回放、時序及故障判讀。

## 修改需求對照表

| 想改的行為 | 先看這裡 | 一起檢查 |
|---|---|---|
| 關節扭矩轉馬達電流、摩擦補償、前饋、反向背隙 | [hand_control.c](My_Hand/hand_control.c) 的 `Hand_ComputeGoalCurrent` | [各指預設參數](My_Finger/finger_model_08.c)、[回放測試](tests/test_replay.c) |
| 位控扭矩公式、ESO、力投影、開迴路力控 | [finger_control.c](My_Finger/finger_control.c) | [finger_runtime.c](My_Finger/finger_runtime.c) 的 `Finger_UpdateControl` 決定實際呼叫的演算法 |
| 各指預設增益、前饋、背隙參數、速度低通係數 | [finger_model_08.c](My_Finger/finger_model_08.c) 的 `thumb_tuning`、`index_tuning`、`middle_tuning`、`VEL_LPF_ALPHA` | 各陣列按單指關節索引排列。暫時調參見下方的 Watch 操作 |
| ESO 頻寬、力或力矩爬升速率、停滯門檻初值 | [finger_runtime.c](My_Finger/finger_runtime.c) 的 `ESO_OMEGA0` 與 `Finger_InitController` | 三指共用的初始化流程，爬升公式在 `My_ForceGen` |
| 手型幾何、質量、慣量、零點、關節限制 | [finger_config_08hand.h](My_Finger/finger_config_08hand.h) | [三指實例與 FK](My_Finger/finger_model_08.c)、[動力學](My_Finger/my_finger.c)、[座標與矩陣運算](My_Finger/finger_math.c) |
| 馬達 ID、軸序、手指對應 | [hand_model_08.c](My_Hand/hand_model_08.c) 的 `axes[]` 和 `hand_model_08.fingers` | 讀回、電流輸出和故障遮罩共用群組順序，修改後更新測試與上位機對照 |
| 模式切換、軌跡啟停、接觸座標、力命令緩衝和觸發 | [finger_runtime.c](My_Finger/finger_runtime.c) | [hand_command.c](My_Hand/hand_command.c) 選擇作用的手指 |
| 軌跡佇列、首段與插值曲線 | [my_trajectory_gen.c](My_TrajGen/my_trajectory_gen.c) | [my_trajectory_gen.h](My_TrajGen/my_trajectory_gen.h) 的 `TRAJ_FIFO_SIZE` 影響每個關節的 RAM |
| 力或力矩爬升的計算方法 | [my_force_gen.c](My_ForceGen/my_force_gen.c) | 單指有各自獨立的力和力矩爬升狀態 |
| CAN ID、解析度、位元配置、DLC | [my_can_table.h](My_App/my_can_table.h)、[app_can_codec.c](My_App/app_can_codec.c) | 下方的 CAN 修改步驟及上位機解碼 |
| 共用型別前置宣告、手指數與軸數 | [hand_types.h](My_Hand/hand_types.h) | 手型的 `axes[]`、群組容量、回授陣列及 CAN 遮罩 |
| CAN 命令、回報組包與入列順序 | [app_can.c](My_App/app_can.c)、[app_can_codec.c](My_App/app_can_codec.c) | [app.c](My_App/app.c) 每輪工作量及 TX 佇列容量 |
| 各指訂閱遮罩、回報頻率與計時 | [app_report.c](My_App/app_report.c)、[app_report.h](My_App/app_report.h) | TIM7 週期、`REPORT_TICK_MS` 和 `finger_report[i]` |
| CAN 佇列容量、FIFO、濾波器、Mailbox | [my_canbus.h](My_CANBus/my_canbus.h)、[my_canbus.c](My_CANBus/my_canbus.c)、[main.c](Core/Src/main.c) 的 CAN1 服務 | 周邊位元率及腳位看 [CubeMX 專案](Hand_driver_v2.ioc) |
| CAN 狀態、丟幀統計與收發故障明細 | [app_can_health.h](My_App/app_can_health.h)、[app.c](My_App/app.c)、[app_can.c](My_App/app_can.c) | [欄位與觸發條件](Hand_fault_handling.md#can-通訊狀態與故障明細)、[App 故障測試](tests/test_app.c) |
| XM430 回讀欄位、位移、原始值與實體單位轉換 | [hand_xm430.c](My_Hand/hand_xm430.c) 的 `Hand_ReadFeedback`、[hand_xm430.h](My_Hand/hand_xm430.h) 的 `HAND_FEEDBACK_BYTES` | [回授結構](My_Hand/hand_feedback.h)、DXL 容量和讀取期限 |
| 九軸回授分派、角度零點扣除、角速度差分 | [Hand_ApplyFeedback](My_Hand/hand_feedback.c) 依軸表分派，[Finger_UpdateJoint](My_Finger/finger_runtime.c) 更新關節 | `cur_vel_list` 保存馬達 rpm，控制用的 `cur_q_dot` 為差分濾波後的 rad/s |
| XM430 工作模式、設定驗證、Torque Enable、輸出暫存器 | [hand_xm430.c](My_Hand/hand_xm430.c) | 模式改變時同步檢查命令單位、初始化、限制值與停機讀回 |
| 控制步驟、運算順序、週期或期限 | [hand_control.c](My_Hand/hand_control.c)、[hand_control.h](My_Hand/hand_control.h) | 同步 TIM6、控制器取樣時間、速度差分及實測最壞耗時 |
| 整手狀態、錯誤碼、警告與停機旗標 | [hand_status.h](My_Hand/hand_status.h) | [CAN 編碼](My_App/app_can_codec.c)、[診斷封包](tests/XM430_faults.md) |
| 故障來源與停機條件 | [hand_fault.h](My_Hand/hand_fault.h)、[hand_fault.c](My_Hand/hand_fault.c) | 來源模組回傳值、[容錯參數](My_Hand/hand_policy.h)、[上板驗收](tests/XM430_faults.md)、[halt_on_fault](My_App/app.c) 及 [故障測試](tests/test_control.c) |
| 板子接線、計時器、UART/DMA、HAL callback | [main.c](Core/Src/main.c)、[CubeMX 專案](Hand_driver_v2.ioc) | [Core/Src](Core/Src) 的周邊初始化與 IRQHandler |

## 程式入口與資料流

[main.c](Core/Src/main.c) 保留 CubeMX 的時鐘、GPIO、DMA、CAN、UART、計時器初始化及 `Error_Handler()`。`USER CODE BEGIN 2` 呼叫 `App_Init()`，`USER CODE BEGIN 3` 輪詢 `App_Poll()`，`USER CODE BEGIN 4` 集中板級函式及六個 HAL callback。變更封包、手指參數、控制器或馬達 ID 時，這兩個呼叫都可以保持原樣。

```text
main.c
  └─ My_App/app.c                        開機、前景排程、停機入口
       ├─ app_port.h                     板級服務宣告與 PA0 急停開關
       ├─ My_CANBus/my_canbus.c          通用 CAN_Frame 與佇列
       ├─ app_report.c                   TIM7 計數、訂閱設定與到期判斷
       ├─ app_can.c                      指令分派、套用訂閱、回報入列
       │    ├─ app_can_codec.c           CAN 封包與實體單位轉換
       │    └─ My_Hand/hand_command.c    手指索引、遮罩、物理量、狀態查詢
       ├─ My_Hand/hand_model_08.c        三指組合與馬達軸序
       │    └─ My_Finger/finger_model_08.c  三指實例、FK、預設參數
       └─ My_Hand/hand_control.c         排程、整手運算順序、扭矩轉電流
            ├─ hand_xm430.c              馬達設定、群組讀寫、零電流與關扭矩確認
            ├─ hand_feedback.c           軸序分派與監控陣列
            ├─ My_Finger/finger_runtime.c    單指初始化、關節更新、模式與控制
            │    ├─ my_finger.c、finger_math.c    運動學、動力學及矩陣運算
            │    ├─ finger_control.c     位控、力控與觀測器
            │    ├─ My_TrajGen           關節軌跡
            │    └─ My_ForceGen          力與力矩爬升
            └─ hand_fault.c              首次故障、通訊復原、停機協調
```

- **整手控制資料**　[app.c](My_App/app.c) 定義 `HandControlContext hand_control`，保存交易、期限、診斷及故障。`hand_control.model` 指向 [hand_model_08.c](My_Hand/hand_model_08.c) 的 `hand_model_08`。這個 [HandModel](My_Hand/hand_model.h) 保存三個手指指標、軸表指標與掌部重力。
- **單指狀態**　[finger_model_08.c](My_Finger/finger_model_08.c) 依拇指、食指、中指分段。每段集中定義該指的正向運動學（FK）函式、預設參數和 [FingerSystem](My_Finger/finger_runtime.h) 實例。三指各自的機構常數放在 [finger_config_08hand.h](My_Finger/finger_config_08hand.h)。
- **模組邊界**　CAN 格式只在 `My_App` 解讀，`My_Hand` 接收 [HandCommand](My_Hand/hand_command.h) 中已換算的物理量。通用佇列、手指與生成器都不需要知道 CAN ID 或馬達 ID。XM430 的通訊與暫存器操作使用既有的 `../Lib/XM430_STM_Library`。

### 手指實例與控制參數

| 手指 | 實例 | FK | 唯讀預設值 | Watch 可調的第一關節 P 增益 |
|---|---|---|---|---|
| 拇指 | `thumb_sys` | `thumb_fk` | `thumb_tuning` | `thumb_sys.controller.K_d[0]` |
| 食指 | `index_sys` | `index_fk` | `index_tuning` | `index_sys.controller.K_d[0]` |
| 中指 | `middle_sys` | `middle_fk` | `middle_tuning` | `middle_sys.controller.K_d[0]` |

[FingerTuning](My_Finger/finger_control.h) 定義單指的預設參數，每個欄位可容納 `MAX_JOINT_NUM` 個關節。`FingerSystem.tuning` 指向該指的 `static const FingerTuning`。即使調整手指排列，參數也跟著實例走。`My_Finger` 可搭配軌跡與力生成器獨立編譯，無須引用整手、CAN、XM430 或 HAL 標頭。

1. **開機載入**　取得首筆回授後，[Hand_InitControllers](My_Hand/hand_control.c) 清零掌部重力，傳入控制週期並逐指呼叫 [Finger_InitController](My_Finger/finger_runtime.c)。單指只清空 `controller`，保留模型與已量測的關節狀態，依 `finger.joint_num` 載入參數。08 手型每指載入三個關節。啟用扭矩後重新取得的回授只更新關節與觀測器歷史，不重新載入增益。
2. **暫時調參**　控制迴圈直接讀取 `controller` 的值。例如在 Watch 改寫 `thumb_sys.controller.K_d[0]`，可用 `thumb_sys.tuning->K_d[0]` 對照預設值。切換模式會保留手動調整的增益。重新初始化控制器或重開機會恢復預設值。目前沒有 Gain Scheduling。
3. **永久修改**　在 [finger_model_08.c](My_Finger/finger_model_08.c) 修改對應手指的 `*_tuning`，重建韌體並回放驗證。調整控制公式則看 [finger_control.c](My_Finger/finger_control.c)。
4. **更換手型**　在 `My_Finger` 建立對應的幾何參數、FK、調校值及手指實例，參照 [finger_model_08.h](My_Finger/finger_model_08.h) 在對應標頭公開實例。在 `My_Hand` 組合 `fingers[]` 與 `axes[]`，每一軸記錄馬達 ID、手指索引和關節索引。最後在 [app.c](My_App/app.c) 更換模型標頭與 `hand_control.model` 的初值。手指數或軸數改變時，另核對 `hand_types.h`、容量及 CAN 索引規則。

### 共用型別與標頭依賴

[hand_types.h](My_Hand/hand_types.h) 集中定義 `FINGER_NUM`、`HAND_AXIS_COUNT`，以及 `HandModel`、`HandControlContext` 的前置宣告。標頭若只接收這兩種型別的指標，引用 `hand_types.h` 即可。宣告實體、存取成員或取得大小時，需再引用 [hand_model.h](My_Hand/hand_model.h) 或 [hand_control.h](My_Hand/hand_control.h)。

[hand_command.h](My_Hand/hand_command.h) 定義命令與查詢介面，[hand_model.h](My_Hand/hand_model.h) 定義機器手模型，兩者各自引用 `hand_types.h`。[hand_command.c](My_Hand/hand_command.c) 同時引用兩個標頭來操作模型。CAN 指令處理、編解碼與回報計時可以只用 `My_App`、`My_CANBus` 和 `My_Hand` 的標頭編譯。

[HandControlContext](My_Hand/hand_control.h) 保存整手控制所需的資料。看 `hand_control` 時，可以依問題展開對應欄位。

| 想知道什麼 | 欄位 | 型別與定義位置 |
|---|---|---|
| 目前處於哪個狀態、上位機會收到哪些診斷 | `status` | [HandStatus](My_Hand/hand_status.h) |
| 第一次致命故障發生在哪個階段、當時的手指或馬達結果 | `fault` | [HandFaultRecord](My_Hand/hand_fault.h) |
| 哪些停機命令已送出、哪些軸已讀回確認 | `stop` | [HandStopRecord](My_Hand/hand_fault.h) |
| 哪一拍漏掉、讀取與運算各花多久 | `timing` | [HandTiming](My_Hand/hand_control.h) |
| DXL 回授讀取錯誤次數、復原進度與最近一次失敗交易 | `dxlComm` | [HandDxlCommHealth](My_Hand/hand_fault.h) |

`status.state`、`status.errorCode`、`status.dxlDetail` 各取一個列舉值，`warningFlags` 與 `stopFlags` 可同時設定多個位元。[CAN 編碼器](My_App/app_can_codec.c) 逐欄填入 8 bytes，與編譯器選用的列舉大小無關。`fault.source` 使用內部的 `HandFaultSource`。例如運算逾時時，來源為 `HAND_FAULT_COMPUTE`，錯誤碼為 `HAND_ERROR_CONTROL_DEADLINE`，狀態從 `HAND_STATE_STOPPING` 變成 `HAND_STATE_HALTED`。

### 板級介面與中斷

[app_port.h](My_App/app_port.h) 宣告 App 需要的 `Board_*` 服務，韌體由 [main.c](Core/Src/main.c) 提供，離線測試由 [test_app.c](tests/test_app.c) 提供。`My_App` 不必引用 `main.h`、`tim.h`、`can.h` 或 `usart.h`。`My_Hand` 繼續使用 XM430_STM，允許庫經由 `dxl_bus.h` 使用 STM32 HAL 型別與 DMA。

| 事件或資源 | main.c 的責任 | 接收端 |
|---|---|---|
| USART6 與 PD15 | 持有常駐 `dxl`，`Board_Init` 提供匯流排及 `DXL_BusConfig` | `App_Init` 使用 `Hand_Attach` 建立馬達群組 |
| PD11～PD14 指示燈 | [Board_SetRecoveryLed](Core/Src/main.c#L322) 控制 PD11 亮滅。[Board_StartHaltedLeds](Core/Src/main.c#L327) 啟動四燈閃爍，保留 PD15 | `DEGRADED` 期間 PD11 持續亮，回到 `RUNNING` 時熄滅。`HALTED` 四燈同步閃爍（亮、滅各 250 ms），`Error_Handler()` 四燈恆亮。詳見[燈號判讀](Hand_fault_handling.md#led-燈號判讀) |
| TIM6 | 核對週期，清除計數及更新旗標，在啟用中斷前傳入 TIM2 起始時間 | [app.h](My_App/app.h) 的 `App_OnControlStart`、`App_OnControlTick` |
| TIM7 | 每 500 µs 通知一次 | `App_OnReportTick` 更新訂閱計數 |
| CAN1 FIFO0 | 讀取硬體幀，FIFO 溢位、讀取或入列失敗時停止 RX 通知 | `App_OnCanRx` 複製到佇列，`App_OnCanRxFault(detail)` 記錄明細並通知前景 |
| PA0 / K1 | 下拉輸入，上升沿中斷或讀到高電位即鎖存 | `Hand_CheckAndLatchFaults` 透過 `Board_ButtonStopRequested` 檢查外部急停 |
| UART TX 完成、錯誤、RX 取消完成 | 在 callback 內立即轉交對應的 DXL 事件 | `DXL_OnTxComplete`、`DXL_OnUartError`、`DXL_OnRxStopped`，維持切向時序 |

換板時先改 CubeMX 與 `main.c` 的接線和板級實作。板級程式不直接讀寫 `HandControlContext` 或 App 的佇列索引。新增模組檔案優先採用所在目錄的前綴，例如 `My_App/app_can.c`。原有 `my_can_table.h`、`my_canbus.c` 等沿用舊名。手部訂閱和編解碼使用手指遮罩、物理量及 `HandCommand`，所以歸在 `My_App`。`My_CANBus` 可在沒有手部標頭的專案單獨使用。

### PA0 急停開關

[My_App/app_port.h](My_App/app_port.h#L10) 的 `APP_BUTTON_ESTOP_ENABLE` 同時控制前景故障判斷和開機等待。預設為 `1`。兩種組態都保留 PA0 上升沿中斷與高電位取樣，Keil Watch 可觀察 `exc_btn_isPressed`。旗標鎖存至 Reset。

| 建置值 | 按鈕觸發後 | 開機等待 |
|---|---|---|
| `1`（預設） | 若為首次故障，鎖定 `HAND_ERROR_BUTTON`（`0x0601`）並執行標準停機 | 可提前結束 |
| `0`（僅供隔離測試） | 僅記錄旗標，無按鈕警告或錯誤，其他故障照常處理 | 完整執行 `HAL_Delay(500)`、`HAL_Delay(100)` |

如需暫時觀察輸入，可在獨立測試 Target 的編譯器 Define 設定 `APP_BUTTON_ESTOP_ENABLE=0`。請對整個 Target 套用相同設定並完整重建。移除覆寫後重建即可恢復預設。**關閉時即使按住 PA0 也會繼續啟用馬達扭矩**，只在模擬環境或動力已隔離的測試台使用。正式上板前確認已恢復 `1` 並完成[急停驗收](tests/XM430_faults.md#pa0-外部急停驗收)。

### 啟動與每輪控制

1. `Board_Init` 啟動 TIM2 微秒時計。`Hand_Attach` 按 `axes[]` 建立群組。`Hand_Prepare` 探測所有軸、選擇 Standard 或 Fast、試讀整組、設定電流模式、驗證零電流並取得回饋。
2. 以回饋初始化角度、速度及 ESO，初始化 CAN 佇列與 Filter。等待 500 ms 後逐軸啟用扭矩並讀回，等待 100 ms 後再用新回饋初始化歷史。預設兩段等待都可被 PA0 中止。未觸發故障才繼續啟動 CAN 和計時器。
3. TIM6 每 1,700 µs 發布輪次與預定時間。前景先檢查故障，再執行到期的 `Hand_Step`。相對預定時刻的讀取、運算與寫入期限為 850、1,450、1,630 µs，剩餘 70 µs。這些是預算，實際耗時須上板量測。
4. [Hand_ReadFeedback](My_Hand/hand_xm430.c) 一次讀取每軸位址 126～135 的 10 bytes。整組成功才更新。[Hand_ApplyFeedback](My_Hand/hand_feedback.c) 依匯流排順序留下三組監控陣列，再按軸表把位置與電流交給 [Finger_UpdateJoint](My_Finger/finger_runtime.c)。控制速度沿用角度差分與低通濾波。
5. `Hand_Compute` 依序更新九軸回饋、各指重力、各指動力學、各指控制、各指電流，最後按軸表組成 `goal_current_list`。由 `Hand_WriteCurrents` 呼叫 `XM430_SyncWriteGoalCurrent`。
6. 若回授讀取失敗且允許略過，前景暫緩一般 CAN 收發，在等待下一拍時呼叫 [Hand_MonitorDxlRecovery](My_Hand/hand_fault.c#L131) 監測匯流排安靜時間及回授、輸出時效。下一拍由 `Hand_Step` 呼叫 [Hand_TryRecoverDxlBus](My_Hand/hand_fault.c#L149)，復原成功後才重新讀取回授。
7. 沒有到期的控制工作且未等待復原時，每次 `App_Poll` 最多取 4 筆 CAN RX，依序處理手指、關節、感測器回報，最後最多送 3 筆 CAN TX。各筆收發及各類回報之間重新檢查控制輪次和故障。CAN RX 中斷只搬資料，每次最多 3 筆。TIM7 每 0.5 ms 更新已訂閱的計數器。

## 修改扭矩與電流命令

1. **要改扭矩來源**　從 [Finger_UpdateControl](My_Finger/finger_runtime.c) 追到 [finger_control.c](My_Finger/finger_control.c)。位控呼叫 `jointAngController_InvDym`，力控先做 `ForceRamp_Update` 與 `computeProjF_4x3_FR`，再呼叫 `fingerForceCtrl_Open`。Idle 令 `tau_d` 為零。
2. **要改轉換公式**　修改 [Hand_ComputeGoalCurrent](My_Hand/hand_control.c)。輸入 `tau_d[j]` 為 N-mm，輸出 `goal_current[j]` 為 mA。基礎電流沿用 `tau_d × 0.571428f`。若要換成實驗辨識的分段曲線，先替換 `ctrl_goal_current` 的計算，維持正負方向和單位，再視需求決定是否保留後續補償。
3. **要改位控補償**　角度誤差超過 `bl_ang` 時依扭矩方向選擇摩擦偏移。位控加上帶符號的偏移、速度與加速度前饋。電流跨過 ±4 mA 的方向判定區後若偵測到反向，背隙補償會在指定週期內以 `bl_current × prev_sign` 取代合計電流。只調數值時修改 [各指預設參數](My_Finger/finger_model_08.c) 的 `Ipos_offset`、`Ineg_offset`、`ffd_vel`、`ffd_acc` 和 `bl_*`。其他模式直接輸出基礎電流。
4. **要改電流送出的軸序**　讀回與輸出都用 `axes[]` 的同一筆 `{id, finger, joint}`。XM430 的電流單位編碼與限流檢查由庫進行，手部傳入 mA。變更後驗證正轉、反轉、零點、模式切換及九軸寫入封包。

## 修改 CAN 協定

封包表用十進位 ID。B0 表示第一個資料 byte，多 byte 整數採低位元組在前。單指編號 0、1、2 是拇指、食指、中指。遮罩 bit 0、1、2 依序對應這三指。回覆使用標準資料框、DLC 8。只接受標準資料框。Ping 的 DLC 可為 0 或 8，其餘 ID 至少須涵蓋表內全部欄位。

| RX ID | 欄位與動作 |
|---|---|
| 0 | Ping，回覆 101 |
| 1、2 | 1 的 B0 選手指，B1 暫存模式 0 Idle、1 位控、2 力控。2 的 B0 依遮罩套用 |
| 3 | B0 手指、B1 關節、B2～3 無號時間戳 × 0.05 s、B4～5 有號位置 × 0.001534 rad、B6～7 有號速度 × 0.024 rad/s |
| 4 | B0 的每個 bit 都會寫入對應手指的軌跡 Enable。未設的 bit 會停用該指 |
| 5、6 | B0 手指，B1 的 bit 5 到 bit 0 依序選擇 Fx、Fy、Fz、Tx、Ty、Tz。B2～7 是三個有號 16 位值。5 為平移 × 0.05 mm，6 為旋轉 × 0.001 rad |
| 7、8、9 | 7、8 的 B0 選手指，B1～6 暫存三個有號 16 位分量。7 為力 × 0.01 N，8 為力矩 × **0.01 N-mm**。9 的 B0 依遮罩觸發，按已選分量組成命令 |
| 10 | B0～5 掌部重力向量，三個有號 16 位值 × 0.001 m/s² |
| 11 | B0 遮罩。B1 無號時間 × 0.05 s，B2～4 分別為有號 8 位角度誤差 × 0.00767 rad、速度 × 0.024 rad/s、扭矩 × 4 N-mm |
| 12、13、14 | B0 更新整個訂閱遮罩，B1 為 Hz。依序訂閱手指、關節、感測器姿態。取消訂閱時清除對應 bit |
| 15 | B0 bit 0～2 清除對應手指的關節警告並把軌跡進度歸零。bit 7 只清整手累積警告，保留關節警告及容錯統計。`0x87` 同時清除整手及三指警告 |

| TX ID | 回報內容 |
|---|---|
| 100、101 | 100 為一次故障通知，101 回覆 Ping。B0 狀態、B1～2 Error、B3～4 Warning（B3 bit 7 表示有關節警告）、B5 `status.dxlDetail`、B6～7 停機結果。見[封包與驗證步驟](tests/XM430_faults.md) |
| 102 | B0 手指、B1 模式、B2 所有關節軌跡是否完成、B3 全指關節最大停滯量、B4 關節警告遮罩、B5～7 保留並填 0 |
| 103 | B0 手指、B1 關節、B2 軌跡進度、B3～4 有號關節角、B5 停滯量、B6～7 警告碼 |
| 104、105 | B0 手指，B1～6 三個有號 16 位分量。依序回報感測器平移和旋轉，解析度沿用 5、6 |

**上位機解碼**　ID 100、101 的 B5 一律讀作 DXL 詳細碼。手指控制失敗時，B1～2 為 `02 04`（`0x0402`），B5 為 `00`。上位機應忽略 ID 102 的 B5～7，避免把保留值誤判為整手正常且無警告。查詢整手狀態與警告時，送 ID 0 Ping，讀取 ID 101 的 B0 及 B3～4。

**從整手查到關節**　ID 100／101 的 B3～4 直接取自 `hand_control.status.warningFlags`。任一有效關節的 `warning_code[j]` 非零，[整手層](My_Hand/hand_command.c) 就會設定 bit 7（`HAND_WARN_FINGER`，遮罩 `0x80`）。可訂閱 ID 102 讀 B4 找出關節，再讀 ID 103 的 B6～7 確認原因。ID 15、B0 = `0x80` 會保留關節警告。清除最後一個關節警告時，bit 7 隨即歸零。詳見[警告與清除範例](Hand_fault_handling.md#整手與關節警告)。

### 各指回報控制與 CAN 分工

[app.c](My_App/app.c) 持有 `FingerReportControl finger_report[FINGER_NUM]`，索引 0、1、2 依序代表拇指、食指、中指。[AppCanContext](My_App/app_can.h) 的實例 `app_can` 保存 `model`、`tx_queue`、`reports` 及 `status` 指標，並以 [`AppCanHealth`](My_App/app_can_health.h) 集中管理 CAN 啟動、故障通知、TX 等待、丟幀與無效幀計數及故障明細。`app_can.reports` 指向同一份 `finger_report`。`App_Init` 在啟用中斷前綁定 `status` 與其他指標，並呼叫 `AppReport_Init` 清空各指訂閱。

| 設定 ID | Watch 表達式，以下以食指為例 | 到期時依序入列 |
|---|---|---|
| 12 | `finger_report[1].finger_state` | 102 手指狀態 |
| 13 | `finger_report[1].joint_state` | 103 各關節，依關節索引遞增 |
| 14 | `finger_report[1].sensor_pose` | 104 平移、105 旋轉 |

1. [AppCan_ProcessFrame](My_App/app_can.c) 呼叫 `AppCan_Decode`。Ping 回覆直接入列，控制指令交給 `Hand_ApplyCommand`，訂閱交給 `AppReport_Subscribe`。
2. 每筆設定只更新指定類型，B0 取代該類型的整個手指遮罩。選中時設定 `enabled`、清零 `tick_count` 並寫入 `frequency_hz`。未選中時只關閉 `enabled`，上次頻率和計數仍可查看。現行啟用條件只看遮罩，B1 為零時未另外停訂或新增警告。
3. TIM7 透過 `App_OnReportTick` 呼叫 [AppReport_Tick](My_App/app_report.c)，每 0.5 ms 逐指更新已啟用的計數。前景由 `AppReport_GetDue` 沿用 `0.5f * tick_count >= 1000.0f / frequency_hz` 判斷。10 Hz 在第 200 個 tick 到期，實際入列時點取決於前景排程。
4. [AppCan_QueueReports](My_App/app_can.c) 依手指狀態、關節狀態、感測器姿態的順序，對每類逐指組包。每指該類的全部封包嘗試入列後才清零計數。若 TX 佇列已滿，每幀入列失敗都會累加 `app_can.health.txDropCount`，仍完成該類的其餘嘗試，再向 App 回傳失敗。

### Unit byte 編碼與上位機相容性

**ID 102 B3（最大停滯量）、ID 103 B2（軌跡進度）和 B5（關節停滯量）使用無號 8 位整數。** [unit_byte](My_App/app_can_codec.c) 先限制數值至 0～1，再將數值乘 255 並四捨五入。上位機以 `uint8_t` 讀取，除以 `255.0f` 還原。若原本使用 `int8_t`，請同步更新，否則 `0x80～0xFF` 會被解讀成負值。其餘欄位沿用既有正負號與單位。

| 物理量 | 0 | 0.1 | 0.4 | 0.5 | 0.8 | 0.9 | 1 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 傳輸值 | 0 | 26 | 102 | 128 | 204 | 230 | 255 |

### 保留的行為

- 進入位控時，若先前已 Enable 但第一點無效，會以實測角度為終點並取消 Enable。已處於位控且保持位置時，空佇列重新 Enable 會留下警告，下一拍由軌跡產生器維持原終點、清除 Enable 並將速度與加速度命令歸零。最後一段仍在插值時，佇列已空也可以重送 Enable，該段會繼續執行。中途 Disable 則保持當下的 `q_cmd`。
- ID 102 的 `maxStall` 取同一指所有關節的最大值。現有程式提供停滯門檻與回報，沒有新增 `stalled_level` 的估算器。
- 三指全部同時到期可產生 3 筆手指、9 筆關節及 6 筆姿態資料，實際送出仍受 Mailbox 與 TX 預算限制。

### 範例一　修改 ID 8 力矩格式

1. 調整解析度時，在 [my_can_table.h](My_App/my_can_table.h) 找 `CAN_TORQUE_RESOLUTION`。ID 11 的停滯扭矩門檻另用 `CAN_TAUM_RESOLUTION`。
2. 若改欄位起點、正負號、資料寬度或分量順序，改 [AppCan_Decode](My_App/app_can_codec.c) 的 `CANID_FINGER_TORQUE_CMD`。只要解碼後仍是三個 N-mm 值，單指緩衝與電流公式都可沿用。
3. 以目前格式測試 `00 E8 03 18 FC 00 00 00`，拇指應暫存 `[10, -10, 0]` N-mm。再送 ID 9 並設 B0 為 `01`，檢查已選分量是否套用。同步上位機與 [test_replay.c](tests/test_replay.c) 的輸入、單位和預期值。

### 範例二　新增命令或週期回報

- **新增接收命令**　在 ID 表分配未使用編號。在 [app_can_codec.c](My_App/app_can_codec.c) 解出欄位並轉為物理量。能沿用既有 `HandCommandKind` 時直接交給既有路由。需要新語意時，在 [hand_command.h](My_Hand/hand_command.h) 新增型別與資料，單指命令在 [apply_single](My_Hand/hand_command.c) 分派，群組命令在 `apply_group` 處理遮罩。單指狀態更新放進 [finger_runtime.c](My_Finger/finger_runtime.c)。
- **新增週期回報**　在 [app_report.h](My_App/app_report.h) 的 `REPORT_COUNT` 前新增列舉值，並在 `FingerReportControl` 增加具名的 `ReportControl` 成員。在 [app_report.c](My_App/app_report.c) 更新 `select_report` 及 `AppReport_Tick`。編解碼器需新增訂閱 ID 對應及輸出編碼，整手命令模組提供所需的狀態查詢。在 [AppCan_QueueReports](My_App/app_can.c) 明確區分新回報與感測器姿態分支。前景按列舉順序巡訪，新增後檢查頻率、順序、每輪送出量及佇列容量。
- **回歸測試**　至少確認未選取手指不受影響、負數正確解碼、邊界值的量化方式、觸發前後的狀態、回覆 ID、DLC 與各 byte。未知 ID 會忽略。若有意更動協定或公式，先核對新舊差異，再更新測試基準。

## 故障處置及除錯

各模組回報自己的狀態。軌跡佇列滿、首點無效等保留在單指 `warning_code[j]`。單指控制失敗回傳 `FingerResult`。CAN 中斷先在 `app_can.health.faultDetail` 記錄接收故障明細，再將 `hand_control.pendingIrqFault` 設為 `HAND_FAULT_CAN_RX` 並停止 RX 通知。只有前景會鎖存整手故障與執行停機交易。

1. [Hand_CheckAndLatchFaults](My_Hand/hand_fault.c#L230) 依序檢查外部急停、待處理的 CAN RX 中斷故障與 DXL UART 錯誤，回傳是否已有致命故障。整手只鎖定第一筆。`Hand_Fail` 記錄來源與 DXL 結果。`Hand_FailFingerControl` 保留發生錯誤的 `fault.fingerIndex`（從 0 起算）和 `fault.fingerResult`。兩條路徑都保留當時最近一筆交易的 `fault.dxlDiag`，後續停機讀寫不會覆寫它。
2. App 層的私有函式 [halt_on_fault](My_App/app.c#L231) 統一處理致命故障的停機流程。它先停用 TIM6、TIM7 的更新中斷與一般 CAN 接收通知，再由 `Hand_StopOnFault` 執行停機。進入 `HALTED` 後啟動四顆 LED 同步閃爍，再由 [service_halted_can](My_App/app.c#L34) 嘗試送出一次 ID 100，並回覆 Ping。若 CAN 啟動失敗且無法提供診斷，經 `Board_Fatal` 進入 `Error_Handler()`，四燈恆亮。
3. [Hand_TryStopMotors](My_Hand/hand_xm430.c) 在運轉中優先群寫 0 mA，逐軸讀回 Goal Current。核對 `stop.zeroCurrentMask`。寫入或確認失敗時嘗試整組 Torque Disable。尚未完成扭矩啟用後的回授或遇到硬體 Alert 時，直接走停扭矩流程，另查 `stop.torqueOffMask`。通訊失效可能使兩者都無法完成。
4. [hand_policy.h](My_Hand/hand_policy.h) 目前允許 Idle、位控及力控在符合條件時略過 CRC 錯誤。上一輪任一軸的命令絕對值超過 500 mA 就不允許略過。連續容許 2 次，但兩次略過後的正常更新間隔約為 5.1 ms，會受到 4.3 ms 的回授與輸出時限限制。這組參數尚未上板驗證。首次驗收先用 `HAND_DXL_MODE_MASK=0`，後續步驟見 [XM430 故障驗證](tests/XM430_faults.md)。

先看 `hand_control.status` 的 `state` 和 `errorCode`，再查 `warningFlags` 與 `stopFlags`。`warningFlags` 的 bit 0～5 累積整手警告，bit 6 保留，bit 7 在手指命令與控制運算後更新，無須送 Ping。bit 7 為 1 時，展開各指的 `controller.warning_code[j]` 查原因。

**PA0 外部急停**　[急停開關](#pa0-急停開關)啟用時，開機、正常控制或通訊復原時按下 K1，若尚無已鎖定的故障，前景會鎖定 `HAND_FAULT_BUTTON`，經標準流程進入 `HALTED`。CAN ID 100／101 的 B1～2 為 `01 06`（`HAND_ERROR_BUTTON = 0x0601`），B5 為 `00`，B6～7 回報實際停機結果。放開按鈕或清警告都無法恢復運作。確認機構可安全重新啟動後，放開按鈕並人工 Reset。

此功能依賴前景執行與馬達通訊。九軸零目標確認成功時仍保留扭矩使能，請另備獨立斷能手段。詳見[按鈕處理流程](Hand_fault_handling.md#pa0-外部急停)及[實機驗收](tests/XM430_faults.md#pa0-外部急停驗收)。

### Keil Watch 與變數歸屬

[Keil 設定](MDK-ARM/Hand_driver_v2.uvoptx) 的 Watch 1 可直接展開 `hand_control.status` 和 `hand_control.fault`，Watch 2 可查看 `hand_control.stop`、`hand_control.timing` 及完整的 `hand_control`。各模組仍在自己的 .c 檔定義和管理狀態，供監看用的符號保留外部連結。正式跨模組操作沿用函式介面，公開標頭不為除錯額外宣告全域變數。中斷共用的旗標與計數保留 `volatile`。

| 查看內容 | Watch 表達式 |
|---|---|
| 首次故障與 DXL 通訊診斷 | `hand_control.fault.source`、`hand_control.fault.dxlResult`、`hand_control.fault.dxlDiag`、`hand_control.dxlComm` |
| 手指控制失敗 | `hand_control.fault.fingerResult`、`hand_control.fault.fingerIndex` |
| 停機確認 | `hand_control.stop.zeroCurrentMask`、`hand_control.stop.torqueOffMask` |
| 本輪計時與馬達物件 | `hand_control.timing.elapsedUs`、`time_pass`、`myServoList`、`dxl`、`servoBound` |
| 手型、軸序、重力 | `hand_model_08.fingers`、`hand_model_08.axes[0]`、`hand_model_08.gravity` |
| 最近一次完整的九軸回授 | `hand_control.feedback`，第一軸資料可看 `hand_control.feedback.axis[0]` |
| 手指與九軸資料 | `thumb_sys`、`index_sys`、`middle_sys`、`goal_current_list`、`cur_ang_list`、`cur_vel_list`、`cur_current_list` |
| 通訊與按鍵 | [`app_can.health`](Hand_fault_handling.md#can-通訊狀態與故障明細)、`can_rx_queue`、`can_tx_queue`、`exc_btn_isPressed` |
| 拇指關節回報 | `finger_report[0].joint_state.enabled`、`finger_report[0].joint_state.frequency_hz`、`finger_report[0].joint_state.tick_count` |

## 建置與專案維護

- [Keil 工程](MDK-ARM/Hand_driver_v2.uvprojx) 按 `My_*` 模組和外部庫分組。新增 .c 檔時加入對應群組，核對 [uvoptx](MDK-ARM/Hand_driver_v2.uvoptx)。新增目錄同步更新 IncludePath、[VS Code 設定](.vscode/c_cpp_properties.json) 與測試編譯路徑。測試檔不加入韌體。
- CubeMX 重新產生後確認 `App_Init`、`App_Poll` 留在 USER CODE 區，板級服務與 HAL callback 保留在 [main.c](Core/Src/main.c) 的 `USER CODE BEGIN 4`，每個 callback 只提供一份實作。保留 TIM2 1 MHz、TIM6 1,700 µs、TIM7 500 µs 和 USART6 DMA。CAN1 使用 Filter Bank 0，F407 的 CAN2 起始 Bank 明確指定為 14，避免 HAL 使用未初始化的分界值。
- 更換版本後重新建置，用新 AXF 載入偵錯符號。位址與結構偏移量可能改變。
- 離線驗證及上板前檢查見 [tests/README.md](tests/README.md)。模擬器無法量測實體 UART 切向、CAN 負載、最壞控制耗時及 4 KiB 堆疊餘裕。
