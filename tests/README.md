# 九軸機器手整合、測試與除錯

## 離線回放

本版的 [XM430 容錯、CAN 解碼與上板驗收](XM430_faults.md) 列出預設值、測試模式和調整順序。配對的 XM430_STM_Library 為 `1b5736a`。`Board_Init` 與模擬測試都指定 `DXL_RECOVERY_MANUAL`，由機器手控制程式判斷何時復原。`DXL_BusConfig` 與 `DXL_Bus` 已變更，請一起重建韌體與馬達庫的全部 C 檔。

[專案架構與修改指南](../README.md) 說明模組分工、CAN 格式及控制公式。此處記錄可重跑的離線測試和板上驗證方式。

使用相鄰的 `../Lib/XM430_STM_Library`。最初回放基準使用庫 `8c30360` 和機器手 `fd76c7f` 加上已確認的 `max_stall` 最大值修正及 N-mm 註解更正。Keil 工程檔從 `MDK-ARM` 目錄解析，相對路徑會多一層 `../`。韌體排除兩個專案的 `tests` 目錄。所有來源須採一致的 DXL 容量設定，手部需要 `DXL_MAX_DEVICES >= 9` 和 `DXL_MAX_DATA >= 10`。

安裝附 newlib 的 Arm GNU Toolchain 與 Python，從機器手專案根目錄執行。三支腳本都接受 `--cc` 加編譯器完整路徑。回放的浮點位元基準使用 Arm GNU 15.3.Rel1（GCC 15.3.1），Cortex-M4、`-O2`、`-mfpu=fpv4-sp-d16`、`-mfloat-abi=hard`、`-fshort-enums`、`-funsigned-char`。

```sh
python -m pip install unicorn==2.1.4 pyelftools==0.32
python tests/run_replay.py
python tests/run_phase5.py
python -B ../Lib/XM430_STM_Library/tests/run_arm.py
```

| 執行項目 | 檢查內容 |
|---|---|
| [run_replay.py](run_replay.py) 的 firmware C link | 核對 Keil 兩份工程清單、重複來源與遺漏模組。使用實際 HAL 與庫交叉編譯並連結清單中的 C 檔。檢查 6 個 HAL callback 和 29 個全域 Watch 物件，另用編譯器核對 Keil Watch 中的 `hand_control` 成員路徑。CAN 分派、編解碼及回報計時另用 `My_App`、`My_Hand`、`My_CANBus` 三個目錄進行語法檢查。通用 CAN 佇列、單指與兩個生成器各自脫離板級 HAL 編譯。未組譯 Keil 啟動檔，產物僅供連結檢查 |
| [test_replay.c](test_replay.c) | 使用實際控制器、模擬九軸回饋和 CAN 命令，覆蓋 RX 0～15、TX 100～105、訂閱時點、位控、力控、混合模式、軌跡啟停、無效首點、反向背隙、最大停滯量與佇列滿。逐 byte 檢查 ID 100、101、102 的 8 bytes，另測未綁定狀態時的 Ping 回覆、256 個無號編碼、半格四捨五入與上下限。`check_report_controls` 覆蓋 10/20 Hz 混合訂閱、遮罩切換、重新訂閱、到期順序及 TX 佇列滿時的逐幀計數。另驗證丟幀只告警、清警告保留統計、計數飽和與重新初始化歸零。`check_finger_tuning` 重排手指，檢查各指的參數綁定、模式切換保留手調增益及重新初始化恢復預設值 |
| [test_can.c](test_can.c) | 使用實際 [main.c](../Core/Src/main.c)，僅在測試編譯時將韌體入口重新命名。以 RAM 模擬計時器，檢查六個 callback、TIM6 排程起點、UART 事件、PA0 上升沿與高電位鎖存、開機等待提前結束及毫秒計時回捲、Filter Bank、每次 IRQ 上限、標準資料框、丟棄延伸及遠端框、故障輪詢與 UART 安靜取樣、TX Header、FIFO 溢位、RX 佇列滿與硬體讀取失敗三種明細及停用 RX 通知 |
| [run_phase5.py](run_phase5.py) 的 [test_control.c](test_control.c) | 使用實際排程、回饋及 DXL 通訊，替代計算函式注入 CRC、逾時、Alert、UART、漏拍、無效電流與 CAN 錯誤。涵蓋 Standard、Fast、混合韌體、未知型號、部分失聯、首次故障、對外錯誤碼與停扭矩確認。另測 `Finger_UpdateJoint` 的首次回授、一般差分、低通濾波與 ESO 初值 |
| [test_app.c](test_app.c) | 實作 [app_port.h](../My_App/app_port.h) 的板級服務，透過 App 事件與九顆模擬馬達執行實際 App，檢查開機順序、`app_can` 與 `hand_control` 的指標綁定、`finger_report` 計數、控制優先、每次 RX 4 筆與 TX 3 筆上限、傳送中插入 TIM6、TIM7 訂閱、PA0 外部急停、`app_can.health` 的七個欄位、CAN TX 失敗到停機的順序 |
| [test_recovery.c](test_recovery.c) 與 `test_app.c` 額外組態 | 實際 DXL 交易加故障注入。驗證 CRC、Timeout、連續次數、滑動窗口、計時回捲、晚到資料、DMA 停收失敗、恢復速度、零電流與備援、開機失敗、故障 Ping。另驗證無效模式和力投影失敗時保留手指索引、停止輸出且首次故障不被覆寫。各組態的驗收條件見下表 |
| 庫的 run_arm.py | 執行原庫提供的 protocol、port、objects、bus、feedback、xm430、recovery、capacity 八組測試 |

### 容錯測試組態

[run_phase5.py](run_phase5.py) 共執行 20 組，其中 6 組測試預設 PA0 急停，1 組測試關閉後的旗標觀察模式。一般控制、App、開機故障、CAN TX 壓力、Bus-off 與三組 CAN RX 故障使用標頭的通訊參數。其餘 5 組在下表指定測試條件。修改 [hand_policy.h](../My_Hand/hand_policy.h) 後，腳本中的固定覆寫值會繼續生效。若要驗證新的板上參數，需同步檢查測試組態及預期結果。

| 案例 | 模式遮罩／電流門檻／連續容許次數 | 檢查重點 |
|---|---|---|
| App 首次失敗 | 0／不適用／不適用 | 第一個 CRC 停機、ID 100 報 `0x0206`、讀回九軸零目標 |
| App Idle | 1／0 mA／1 | 單次 CRC 復原，連續第 2 次報 `0x0201` |
| App 全模式 | 7／500 mA／2 | 連續第 2 次 CRC 後仍等待恢復，輪詢至 4,300 µs 觸發 `0x0203`，期間不新增正常寫入 |
| 回授復原 | 3／5 mA／1 | 開放接收逾時，檢查窗口到期、連續超限、力控排除、電流門檻及 DMA 停收失敗 |
| 回授全模式 | 7／500 mA／2 | 上輪 −500 mA 且三指混合模式可略過 CRC，501 mA 超限。未開放接收逾時，無回覆時停機 |

全模式回授案例只提高模擬馬達的 Current Limit 暫存器，讓測試可以發送 501 mA。實機設定維持原狀。測試結果只驗證韌體判斷，500 mA 及維持時間仍需實測。

### PA0 外部急停測試

[run_replay.py](run_replay.py) 以預設值和 `APP_BUTTON_ESTOP_ENABLE=0` 分別編譯實際板級程式及 [test_can.c](test_can.c)。兩者都要鎖存 PA0 上升沿及開機已按住的高電位。預設組態檢查等待可提前中止與計時回捲。關閉組態用 HAL 替身確認兩次延遲依序收到 500、100 ms，等待期間注入中斷後旗標為真，停機請求為假。

[run_phase5.py](run_phase5.py) 的 `TEST_BUTTON_MONITOR` 使用 `APP_BUTTON_ESTOP_ENABLE=0`，從開機持續模擬按住按鈕。前景應持續取樣、正常完成啟用與控制，按鈕不產生警告或錯誤。之後注入 CAN TX 失敗，仍須依標準流程停機並回報 `0x0502`。

預設啟用時，[test_app.c](test_app.c) 在下列情境核對首次故障、停機前的扭矩狀態、LED、ID 100 與 Ping 回覆的完整 8 bytes。放開按鈕、送 ID 15、再按或收到新控制 tick 後，應維持 `HALTED`，不重複停機或執行馬達交易。

| 測試組態 | 觸發點與預期結果 |
|---|---|
| `TEST_BUTTON_BOOT` | 開機已按住。跳過正常探測與啟用，走停機辨識及關扭矩流程。 |
| `TEST_BUTTON_WAIT=500` | 啟用前等待期間，無軸啟用。 |
| `TEST_BUTTON_ENABLE` | 前三軸已啟用，停止啟用後六軸。 |
| `TEST_BUTTON_WAIT=100` | 九軸已啟用，略過啟用後回授，直接關扭矩。 |
| `TEST_BUTTON_RUNNING` | 同時有控制 tick 和 Ping，優先停機，九軸確認零目標。 |
| `TEST_BUTTON_DEGRADED` | 沿用 App Idle 組態，先完成一次正常輸出，再注入 CRC。等待復原時按下，保留 CRC 警告，主碼為 `0x0601`。 |

[test_control.c](test_control.c) 另在運算期間觸發按鈕，確認本輪不寫正常電流。模擬第七軸拒絕歸零後，應改為關扭矩並讀回 `stopFlags = 0x17FF`，後續 CAN 故障不能改寫按鈕主碼。

### 架構調整與驗證紀錄

每階段都用當時的 Keil 清單執行 C 編譯連結、控制與 CAN 回放及控制故障測試。表內數目包含 HAL 與 XM430 庫的 C 檔。後續新增的 App、CAN 介面與完整寫入封包測試列於最終階段。

| 階段 | 變更 | C 檔數 | 離線結果 |
|---|---|---:|---|
| 0 | 保存原始控制與封包基準 | 38 | 通過 |
| 1 | 搬移 hand_control 和 hand_feedback、更新路徑 | 38 | 通過 |
| 2 | 分離 App、板級事件和通用 CAN 收發 | 41 | 通過 |
| 3 | 分離 CAN 編解碼、訂閱及手部命令 | 44 | 通過 |
| 4 | 分離單指、手型、整手運算與電流轉換 | 49 | 通過 |
| 5 | 分離 XM430 操作及故障處置，加入整合測試 | 51 | 通過 |
| 後續調整 | 無號 unit byte、板級服務及中斷回歸 main.c、App 介面與命名整理 | 49 | 通過 |
| 共用型別及回報方案 B | `hand_types.h` 集中前置宣告，拆出 `app_report.c`，分開 CAN 操作與每指回報狀態 | 50 | 通過 |
| 手指與整手分工 | 手指模型、FK、參數與單指初始化移入 `My_Finger`。整手運算、扭矩轉電流集中到 `hand_control.c` | 49 | 通過 |

Phase 0～5 以相同編譯器和輸入，對重構前後執行逐 byte 比較。52 輪控制中間值、九軸目標、52 筆 41-byte Goal Current 寫入封包及其回傳碼、19 筆 CAN 回報的資料欄共 37,592 bytes，結果一致。

板級調整另比對 37,540 bytes，包含相同的控制值、XM430 寫入封包與 CAN 回覆資料，未再列入 52 筆函式回傳碼。唯一差異為 6 個已完成關節的 ID 103 B2 從 127 變為 255。ID 102 B3 與 ID 103 B5 在此回放為零，另以 0～255 的所有編碼逐一測試。控制與 XM430 寫入摘要不變。原有號 CAN 累計摘要 `0xbb810813` 已依預期的 6 個 byte 差異更新。

回報方案 B 和後續手指與整手分工調整，各自以該次修改前的工作目錄快照為對照，使用相同輸入與既有摘要。兩次額外比對均得到下列結果。日常測試不依賴舊版目錄。

- 52 輪控制結果、52 筆 XM430 寫入封包及 19 筆 CAN 資料欄共 37,540 bytes，逐 byte 相同。
- 在模擬器中執行 1,000 個 TIM7 tick，混合不同頻率、遮罩切換、零頻率及略過部分前景輪詢。逐 tick 比對三指各三類的啟用狀態、頻率、計數，以及 174 筆輸出的產生時點、ID、DLC、資料和總筆數，共 83,962 bytes，逐 byte 相同。

手指與整手分工調整另做以下一次性驗證。

- 比對三指的十組控制參數、ESO 係數、週期、兩種爬升速率、低通係數、零點和每指 100 組 FK 結果，共 4,392 bytes，逐 byte 相同。
- 在 Cortex-M4 模擬器中，於兩次位控計算之間直接寫入 `thumb_sys.controller.K_d[0]`。固定命令為 0.1 rad，增益從 650 改為 700 後，`org_control_law[0]` 從 65 變成 70。切換到 Idle 再回到位控仍為 700，重新執行 `Hand_InitControllers` 才恢復 650。
- `My_Finger`、`My_Hand` 與 `My_App/app*.h` 共 18 個標頭各自作為第一個標頭通過編譯檢查。四個 `My_App` 來源檔都沒有引入 `main.h` 或板級周邊標頭。以 Arm GCC 的 DWARF 檢查 Keil 設定中的 19 筆 Watch 表達式，均可對應到變數與欄位。Keil AXF、Watch 實際顯示與中斷時序仍需上板確認。

整手診斷重構後，另以 Arm GCC 15.3.1 做了以下一次性驗證。

- 以 `My_Finger`、`My_Hand` 及 `My_App/app*.h` 共 20 個標頭分別作為第一個標頭編譯，並核對文件中的 `hand_control` 成員路徑。以 ELF 符號與 DWARF 型別確認 Keil 兩個 Watch 視窗共 21 筆設定的變數和成員名稱。
- `-fshort-enums` 與 `-fno-short-enums` 下的 `HandStatus` 分別為 8 和 16 bytes，兩次回放的控制、馬達寫入與 CAN 摘要均符合下表，ID 100 和 101 的固定 8 bytes 測試也通過。後者與預編譯系統函式庫的列舉大小不一致，連結時會出現警告，僅用來驗證封包編碼。日常測試沿用 `-fshort-enums`。

每次執行 [test_replay.c](test_replay.c) 會重新檢查以下 FNV-1a 32 位摘要，並個別檢查 CAN ID、DLC、筆數與順序。

| 基準 | 預期摘要 |
|---|---|
| 每輪角度、速度、扭矩、位置命令、ESO、投影力、警告、插值狀態及九軸 mA | `0xc00571b0` |
| 上述摘要繼續累計 19 筆 CAN 資料欄 | `0x1d3e8513` |
| 52 筆 XM430 寫入封包，含 ID、原始電流與 CRC | `0xd0a0a037` |

失敗時先看 `CHECK` 行號、工具鏈、輸入與是哪一類摘要不同。不同編譯器或數學庫可能改變浮點末位。更新基準前，應確認差異來自預期的行為變更。離線驗證不代表實機達到時序要求。

### Arm GCC 建置比較

用上述選項保留控制相關 IRQ，採相同的 C 檔連結方法比較。單位為 bytes。此表用於查看重構造成的相對差異，實際 Keil 映像需另看 AXF 與 map 檔。

| GNU size 欄位 | 重構前 | Phase 5 | 板級調整後 | 回報方案 B | 手指與整手分工後 |
|---|---:|---:|---:|---:| ---: |
| text | 49,748 | 48,836 | 48,828 | 48,852 | 49,096 |
| data | 35,304 | 35,224 | 35,224 | 35,224 | 35,232 |
| bss | 6,876 | 6,976 | 6,968 | 6,972 | 6,972 |
| data + bss | 42,180 | 42,200 | 42,192 | 42,196 | 42,204 |

回報方案 B 讓 `AppCanContext.reports` 指向 `finger_report`，靜態 RAM 增加 4 bytes。手指與整手分工後，每個 `FingerSystem` 新增一個指向唯讀 `FingerTuning` 的指標。依本次 GNU size 結果，靜態 RAM 合計增加 8 bytes，`text` 增加 244 bytes。`-fstack-usage` 顯示五版最大單一函式堆疊框架都在 `getInverseDynamics`，最初為 928 bytes，後四版均為 920 bytes。此數字未累加整條呼叫鏈或中斷堆疊，上板仍要量測堆疊高水位。

## 啟動與上板條件

正式韌體開機會設定馬達並自動啟用扭矩。先固定機構、移除負載，準備獨立停機手段。預設 PA0 觸發[韌體急停](XM430_faults.md#pa0-外部急停驗收)。通訊失效時馬達可能保持前次輸出，停扭矩也可能使負載掉落。

1. 第一次上板先用 `HAND_DXL_MODE_MASK=0` 完整重建。移除覆寫會回到全模式、500 mA、連續 2 次的組態。確認 TIM2 持續以 1 MHz 計數，TIM6 為 1,700 µs，CAN1 為 100 kbit/s，Keil 的堆疊保留 4 KiB。重新生成 CubeMX 後核對庫路徑與新增的來源檔。
2. `Hand_Prepare` 在共用的 250 ms 期限內逐顆 Ping 並讀取設定，確認型號為 XM430-W350 或 W210、Status Return Level 為 1 或 2。預設全數支援 Fast 才選 Fast，否則選 Standard。寫入設定前以選定模式試讀實際的九軸資料。若要量測標準模式，將 [app.c](../My_App/app.c) 的 `HAND_TRY_FAST_SYNC_READ` 設為 `false` 後重建。試讀失敗會鎖定，控制中不會重試或切換模式。
3. 啟動時所有軸須關閉扭矩。若 MCU 單獨重設後仍有已啟用的軸，僅對確認為電流模式、零目標且已通過其餘檢查的軸先關扭矩並讀回。限流值必須有效、Drive Mode 的 Torque On by Goal Update 位元為零。僅在有差異時設定電流模式及 Return Delay Time，逐軸讀回設定與零電流目標。改變模式後重讀限流值。設定與啟用階段每次通訊的逾時為 10 ms。參考 [ROBOTIS XM430 控制表](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#operating-mode11)。若零目標無法讀回，不會繼續啟動。
4. 逐軸確認扭矩啟用，等待完成後以新回饋重設濾波與觀測器初值，再啟動 TIM6。正常控制維持角度差分與低通濾波，`cur_vel_list` 另保留馬達回報的 rpm。
5. 用邏輯分析儀核對 TIM6 到期、USART6 TX、PD15 切向、最後一包回覆與寫入 TC。分別量測位置、力、混合模式與 CAN 高負載，檢查最壞耗時、漏拍與堆疊水位。模擬測試無法證明硬即時上限。

## 回饋與群組順序

[Hand_Attach](../My_Hand/hand_xm430.c) 依 [axes 表](../My_Hand/hand_model_08.c) 建立 `hand_control.group`。每筆讀取由 [Hand_ReadFeedback](../My_Hand/hand_xm430.c) 呼叫 `DXL_SyncReadBlock`，從 126 讀每顆 10 bytes，輸出共 90 bytes。各列偏移量 0、2、6 分別對應電流、速度、位置，每軸長度在 [hand_xm430.h](../My_Hand/hand_xm430.h) 設定，回授欄位定義在 [hand_feedback.h](../My_Hand/hand_feedback.h)。改變控制狀態組合時一併檢查讀取長度、偏移、單位與時間預算。

| 群組索引與遮罩位元 | 目前 ID | 對應關節 |
| --- | --- | --- |
| 0、1、2 | 1、2、3 | 拇指 TMC、PIP、IP |
| 3、4、5 | 4、5、6 | 食指 MCP、PIP、DIP |
| 6、7、8 | 7、8、9 | 中指 MCP、PIP、DIP |

`hand_control.feedback` 只在整筆讀取成功後更新。讀取失敗時，偵錯器仍可能顯示上一筆有效值。先看 `hand_control.readDiag.result` 和 `hand_control.fault.source`。控制迴圈不會拿失敗的讀取結果產生下一筆電流命令。

## 回報及 Watch 驗證

[封包編碼測試](test_replay.c#L203) 比對以下資料段（十六進位），並確認 DLC 為 8。

| ID | 測試條件 | 預期 B0～7 |
|---|---|---|
| 100、101 | 連續讀取失敗，DXL 詳細碼為 CRC，九軸零目標均已確認 | `03 01 02 01 00 0D 00 0E` |
| 100、101 | 手指控制失敗，零電流未完整確認，備援關扭矩全數確認 | `03 02 04 00 00 00 FF 17` |
| 102 | 食指位置控制、軌跡完成、最大停滯量 0.5，第一及第三關節有警告 | `01 01 01 80 05 00 00 00` |

[關節警告回放](test_replay.c#L240) 觸發拇指佇列滿與無效 DLC，先檢查 `hand_control.status.warningFlags` 為 `0xA0`，再送 Ping 比對 ID 101 的 B3～4。只清整手累積警告後，兩者都是 `0x80`。再加入中指第三關節警告，清拇指後仍為 `0x80`，ID 102 的 B4 為 `0x04`、B5～7 全零，ID 103 的 B6～7 保留關節警告碼。清中指後兩者歸零。另驗證 ID 15 的 `0x87`、未使用的關節欄位、警告碼高位元組及只清關節時保留 CRC 警告。

[控制運算測試](test_recovery.c#L232) 讓拇指軌跡在進度 50% 時中止。無論該輪成功，或食指接著因模式無效而停機，`warningFlags` 都會在該輪設好 `HAND_WARN_FINGER`。

[訂閱測試](test_replay.c#L84) 另檢查整手狀態未綁定，以及整手狀態為 `DEGRADED` 且警告為 `0x8021` 的情況。ID 101 反映對應的狀態與警告，ID 102 的 B5～7 都保持為 0。這裡直接測試組包，實際 App 在等待 DXL 復原時會暫緩一般回報。

在 [Keil 設定](../MDK-ARM/Hand_driver_v2.uvoptx) 的 Watch 2 展開 `finger_report`。三個索引依序為拇指、食指、中指。可在模擬測試的 [check_report_controls](test_replay.c) 對照下表。輸入採十進位 CAN ID 與資料值。

| ID 與前兩個 byte | 監控項目 | 預期結果 |
|---|---|---|
| 12，`1 10` | `finger_report[0].finger_state` | 10 Hz，200 tick 到期，入列 ID 102 |
| 13，`2 20` | `finger_report[1].joint_state` | 20 Hz，100 tick 到期，依關節順序入列 3 筆 ID 103 |
| 14，`4 10` | `finger_report[2].sensor_pose` | 10 Hz，200 tick 到期，依序入列 ID 104、105 |

每項都可查看 `enabled`、`frequency_hz` 與 `tick_count`。同類型設定會覆蓋該類整個遮罩。未選中時只關閉計數，重新選中會從零開始。三類同時到期時，先入列手指，再入列關節，最後入列感測器姿態。每輪前景最多送出 3 筆，入列和實際傳送的時間可能不同。

在 Watch 展開 [`app_can.health`](../Hand_fault_handling.md#can-通訊狀態與故障明細)，可對照 [test_app.c](test_app.c) 的 CAN 測試。以離線測試的 Arm GCC 和 `-fshort-enums` 編譯，`sizeof(AppCanHealth)` 為 16 bytes，包含它的 `sizeof(AppCanContext)` 為 32 bytes。

| 案例 | 預期結果 |
|---|---|
| FIFO0 溢位、RX 佇列滿、硬體讀取失敗 | 三組都停機並送出 `0x0501`，ID 100 的 B5 為 0。`faultDetail` 依序為 1、2、3。 |
| Bus-off 與 RX 中斷同時待處理 | 前景先鎖定 `0x0503`，`faultDetail` 為 0，`faultEventPending` 保留。 |
| Mailbox 忙碌、TX 佇列滿 | 無法入列的幀才計入 `txDropCount`。等待期間保留 `txWaitStartUs`，連續 100 ms 沒有進展時停機，明細為 5。 |
| 一般 TX 提交失敗 | 立即鎖定 `0x0502`，明細為 4。[食指仍有關節警告](test_app.c#L478) 時，`status.warningFlags`、ID 100 與後續停機 Ping 的 B3 都是 `0x80`。故障事件傳送失敗不再重送，後續 Ping 不改變原明細。 |
| DLC 不符，再清除整手警告 | `HAND_WARN_CAN_INVALID` 清除，`invalidFrameCount` 保留。 |

### LED 測試

- [板級測試](test_can.c#L330) 檢查 `Board_SetRecoveryLed(true)` 只對 PD11 寫一次 SET，呼叫 `Board_SetRecoveryLed(false)` 才寫一次 RESET。停機時先對 PD11～PD14 寫入 SET，再檢查計時回捲後第 249、250、499、500 ms 的切換次數依序為 0、1、1、2。全程不得寫到 PD15 或呼叫延遲函式。
- [App 復原測試](test_app.c#L412) 檢查進入 `DEGRADED` 時點亮 PD11，等待與連續略過控制時不重寫。匯流排復原後，[寫入第一筆新電流](test_app.c#L38) 時 PD11 仍亮，完成控制回到 `RUNNING` 才熄滅。
- 復原失敗轉入停機時，PD11 不會先熄滅。首筆 CRC 直接停機、開機失敗、Bus-off 和停機後重複 Ping 都只在進入 `HALTED` 時啟動一次閃爍。檢查 Bus-off 與處理 Ping 時仍會輪詢燈號。

離線測試驗證函式呼叫與 GPIO 寫入，實際電位與亮滅時機見[上板驗收](XM430_faults.md#led-量測)。

## 時間與故障診斷

下表為 [hand_control.h](../My_Hand/hand_control.h) 的**初始測試預算**。以本輪 TIM6 預定時間為起點，晚進入主迴圈會直接縮短可用時間。

| 階段 | 分配 | 相對期限 |
| --- | ---: | ---: |
| 排程與整組讀取 | 850 µs | 850 µs 前取得有效回饋 |
| 回饋換算與控制運算 | 600 µs | 1,450 µs 前開始寫入 |
| 電流寫入與方向切換 | 180 µs | 1,630 µs 前完成 |
| 額外餘裕 | 70 µs | 1,700 µs 到下一輪 |

在偵錯器查看 [app.c](../My_App/app.c) 的 `hand_control` 與 [main.c](../Core/Src/main.c) 的 `dxl`。`hand_control.bus` 指向同一個匯流排。首次故障快照由 [hand_fault.c](../My_Hand/hand_fault.c) 保存。

| 欄位 | 判讀方式 |
| --- | --- |
| `hand_control.readMode` | 本次啟動選定的 `DXL_SYNC_READ` 或 `DXL_FAST_SYNC_READ` |
| `hand_control.group.members[i]->info` | 實際 ID、型號與韌體，需確認 `myServoList[i].identified` |
| `hand_control.feedback.axis[i]` | 同一筆回饋的原始值與 `current_mA`、`velocity_rpm`、`position_deg` |
| `goal_current_list[i]` | 控制器計算的目標電流，實際發送結果另見 `hand_control.writeDiag` |
| `hand_control.timing.sequence / consumed / completed / missed` | 預定輪次、已取走輪次、成功輪數及排程漏拍數 |
| `hand_control.dxlComm.recoveryPending`、`hand_control.dxlComm.totalReadErrors` | 是否正在等待 DXL 匯流排復原、控制期間回授讀取累計失敗次數。詳見 [DXL 通訊診斷](XM430_faults.md#keil-watch) |
| `hand_control.timing.latenessUs / readUs / computeUs / writeUs / elapsedUs / maxElapsedUs` | 排程延遲、各段耗時、已執行部分耗時，以及跑到寫入階段的最長整輪耗時 |
| `hand_control.readDiag / writeDiag` | 該輪各自的交易結果。正常九軸讀取的 receivedMask 為 `0x01FF` |
| `hand_control.status` | 執行狀態、錯誤碼、DXL 詳細碼、警告與停機旗標。`warningFlags` 包含整手累積警告及尚未清除的關節警告摘要 |
| `hand_control.fault.source / dxlResult / dxlDiag` | 首次故障來源、DXL 結果與鎖定時最近一筆交易。停機讀寫不覆寫這三項 |
| `hand_control.fault.fingerResult / fingerIndex` | 若單指運算失敗，確認原因及從 0 起算的手指索引。`FINGER_OK` 時索引無效 |
| `hand_control.startupMotorId`、`hand_control.torqueOnMask` | 啟動時正在處理的馬達 ID、已確認啟用扭矩的軸 |
| `hand_control.stop.attempted / torqueOffSent / torqueOffMask` | 是否進入停機處置、是否向完整九軸送完群組停扭矩、已讀回扭矩關閉的軸 |
| `hand_control.stop.zeroCurrentAttempted / zeroCurrentSent / zeroCurrentMask / fallbackUsed` | 是否嘗試零電流、群寫傳輸完成、已確認零目標的軸、是否轉入關扭矩備援 |
| `hand_control.fault.hardwareStatusMask` | 位元 i 為 1 時，`hand_control.fault.hardwareStatus[i]` 才是該軸有效的硬體錯誤暫存器值。僅於 Alert 且嘗試關扭矩後讀取 |

九軸讀取的指令封包為 23 bytes。Standard 的接收下限為 189 bytes，可能因填充增加。Fast 的合併回覆為 134 bytes。Standard 在中途失敗時可由 `receivedMask` 找出已通過的軸，Fast 整包失敗時遮罩為零。若 `startupMotorId` 非零，單顆交易的裝置錯誤在 `fault.dxlDiag.deviceError[0]`。群組交易則按上表查 `fault.dxlDiag.deviceError[i]`。後續故障處置會更新 `dxl.diag`，請優先保存 `hand_control.fault.dxlDiag`。

## 故障停機

致命錯誤鎖定後停止控制，完成停機處置才進入 CAN 診斷。匯流排需復原時，`Board_BusQuiet()` 每次要求 UART 與 DMA 停止且觀察到連續 6 ms 安靜，單次等待上限 15 ms。兩個值仍需實測。已啟動的系統優先寫入 0 mA 並逐顆讀回目標，失敗時嘗試停扭矩。啟動探測中斷時僅對已辨識的 XM430 嘗試停扭矩。請分別核對 `stop.zeroCurrentMask`、`stop.torqueOffMask`，詳見[停機結果及波形驗收](XM430_faults.md)。故障排除後須人工 Reset。
