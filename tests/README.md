# 九軸機器手整合、測試與除錯

## 離線回放

機器手使用相鄰的 `../../Lib/XM430_STM_Library`，本次離線驗證配對為庫 `14d42a3` 與機器手程式 `ce70746`。Keil 工程檔從 `MDK-ARM` 目錄解析，因此它的相對路徑會多一層 `../`。韌體建置排除兩個專案的 `tests` 目錄。

Keil 工程須包含 `dxl_bus.c`、`dxl_instruction.c`、`dxl_protocol2.c`、`dxl_port_stm32.c`、`xm430.c` 與手部的 [hand_feedback.c](../Core/Src/hand_feedback.c)、[hand_control.c](../Core/Src/hand_control.c)。移除舊的 `my_dynamixel.c`、`xm430_bus.c`。所有檔案採用一致的容量設定，手部至少需要 `DXL_MAX_DEVICES >= 9` 和 `DXL_MAX_DATA >= 10`。

安裝附 newlib 的 Arm GNU Toolchain 與 Python。從機器手專案根目錄執行以下命令。若編譯器不在 PATH，兩個測試程式皆接受 `--cc` 加上執行檔的完整路徑。

```sh
python -m pip install unicorn==2.1.4 pyelftools==0.32
python tests/run_phase5.py
python ../../Lib/XM430_STM_Library/tests/run_arm.py
```

`test_control.c` 使用實際的控制排程、回饋換算、力投影和 XM430 通訊庫。模擬 HAL 提供時間、UART 事件和九軸回覆，測試計算函式會注入逾時與故障。涵蓋 Standard、Fast、混合韌體、未知型號、部分軸失聯、試讀失敗、CRC 錯誤、Alert、漏拍、時間回捲、CAN 故障通知、無效電流、停扭矩確認及故障鎖定。中斷延遲、CAN 硬體負載、機構與真實控制運算耗時仍需在板上測量。

## 啟動與上板條件

正式韌體開機會設定馬達並自動啟用扭矩。先固定機構、移除負載，準備獨立停機手段。原本 PA0 按鍵仍只記錄狀態。通訊失效時馬達可能保持前次輸出，停扭矩也可能使負載掉落。

1. 確認 TIM2 持續以 1 MHz 計數，TIM6 為 1,700 µs，CAN1 為 100 kbit/s，Keil 的堆疊保留 4 KiB。重新生成 CubeMX 後核對庫路徑與新增的來源檔。
2. `Hand_Prepare` 在共用的 250 ms 期限內逐顆 Ping 並讀取設定，確認型號為 XM430-W350 或 W210、Status Return Level 為 1 或 2。預設全數支援 Fast 才選 Fast，否則選 Standard。寫入設定前以選定模式試讀實際的九軸資料。若要量測標準模式，將 `HAND_TRY_FAST_SYNC_READ` 設為 `false` 後重建。試讀失敗會鎖定，控制中不會重試或切換模式。
3. 啟動時所有軸須已關閉扭矩、限流值有效、Drive Mode 的 Torque On by Goal Update 位元為零。僅在有差異時設定電流模式及 Return Delay Time，逐軸讀回設定與零電流目標。改變模式後重讀限流值。設定與啟用階段每次通訊的逾時為 10 ms。參考 [ROBOTIS XM430 控制表](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#operating-mode11)。若零目標無法讀回，不會繼續啟動。
4. 逐軸確認扭矩啟用，等待完成後以新回饋重設濾波與觀測器初值，再啟動 TIM6。正常控制維持角度差分與低通濾波，`cur_vel_list` 另保留馬達回報的 rpm。
5. 用邏輯分析儀核對 TIM6 到期、USART6 TX、PD15 切向、最後一包回覆與寫入 TC。分別量測位置、力、混合模式與 CAN 高負載，檢查最壞耗時、漏拍與堆疊水位。模擬測試無法證明硬即時上限。

## 回饋與群組順序

[main.c](../Core/Src/main.c) 以關節順序建立 `hand.group`。每筆讀取由 `Hand_ReadFeedback` 呼叫 `DXL_SyncReadBlock`，從 126 讀每顆 10 bytes，輸出共 90 bytes。各列偏移量 0、2、6 分別對應電流、速度、位置，欄位定義在 [hand_feedback.h](../Core/Inc/hand_feedback.h)。改變控制狀態組合時一併檢查讀取長度、偏移、單位與時間預算。

| 群組索引與遮罩位元 | 目前 ID | 對應關節 |
| --- | --- | --- |
| 0、1、2 | 1、2、3 | 拇指 TMC、PIP、IP |
| 3、4、5 | 4、5、6 | 食指 MCP、PIP、DIP |
| 6、7、8 | 7、8、9 | 中指 MCP、PIP、DIP |

`hand.frame` 只在整筆讀取成功後更新。讀取失敗時，偵錯器仍可能顯示上一筆有效值。先看 `hand.readDiag.result` 和 `hand.fault`。控制迴圈不會拿失敗的讀取結果產生下一筆電流命令。

## 時間與故障診斷

下表為 [hand_control.h](../Core/Inc/hand_control.h) 的**初始測試預算**。以本輪 TIM6 預定時間為起點，晚進入主迴圈會直接縮短可用時間。

| 階段 | 分配 | 相對期限 |
| --- | ---: | ---: |
| 排程與整組讀取 | 850 µs | 850 µs 前取得有效回饋 |
| 回饋換算與控制運算 | 600 µs | 1,450 µs 前開始寫入 |
| 電流寫入與方向切換 | 180 µs | 1,630 µs 前完成 |
| 額外餘裕 | 70 µs | 1,700 µs 到下一輪 |

在偵錯器查看 `main.c` 的 `hand` 和 `dxl`。

| 欄位 | 判讀方式 |
| --- | --- |
| `hand.readMode` | 本次啟動選定的 `DXL_STANDARD` 或 `DXL_FAST` |
| `hand.group.members[i]->info` | 實際 ID、型號與韌體，需確認 `myServoList[i].identified` |
| `hand.frame.axis[i]` | 同一筆回饋的原始值與 `current_mA`、`velocity_rpm`、`position_deg` |
| `goal_current_list[i]` | 控制器計算的目標電流，實際發送結果另見 `hand.writeDiag` |
| `hand.sequence / consumed / completed / missed` | 預定輪次、已取走輪次、成功輪數及跳過輪數 |
| `hand.latenessUs / readUs / computeUs / writeUs / elapsedUs / maxElapsedUs` | 排程延遲、各段耗時、已執行部分耗時，以及跑到寫入階段的最長整輪耗時 |
| `hand.readDiag / writeDiag` | 該輪各自的交易結果。正常九軸讀取的 receivedMask 為 `0x01FF` |
| `hand.fault / result / faultDiag / startupId` | 首次鎖定原因、結果碼、鎖定時最近一筆交易與啟動時處理的軸。故障停扭矩不覆寫此快照 |
| `hand.torqueOnMask / stopAttempted / stopSent / torqueOffMask` | 啟動已確認的軸、是否嘗試停扭矩、是否已向完整九軸送完群組停扭矩、已讀回扭矩關閉的軸 |
| `hand.hardwareStatusMask` | 有效的 `hand.hardwareStatus[i]` 遮罩。僅於 Alert 且嘗試停扭矩後讀取 |

九軸讀取的指令封包為 23 bytes。Standard 的接收下限為 189 bytes，可能因填充增加。Fast 的合併回覆為 134 bytes。Standard 在中途失敗時可由 `receivedMask` 找出已通過的軸，Fast 整包失敗時遮罩為零。若 `startupId` 非零，單顆交易的裝置錯誤在 `faultDiag.deviceError[0]`。群組交易則按上表查 `faultDiag.deviceError[i]`。後續故障處置會更新 `dxl.diag`，請優先保存 `hand.faultDiag`。

## 故障停機

故障後主迴圈不再產生正常命令。若前一筆傳輸需復原，先等待 DMA 停止及 UART 接收端連續安靜 6 ms，等待上限 15 ms，這兩個值也需實測。只有匯流排可用時才發送群組停扭矩，再逐軸讀回，必要時個別補送停扭矩。若啟動探測中斷，會嘗試重新辨識尚未確認的軸，僅對已辨識的 XM430 送停扭矩。部分群組即使送完，`stopSent` 仍為 `false`。`torqueOffMask` 維持原九軸順序。恢復通訊只用於故障處置。若 `torqueOffMask` 未達 `0x01FF`，無法確認所有軸已停扭矩。故障排除後須人工重設，不會自動重啟控制。
