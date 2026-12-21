# 九軸控制迴圈驗證

## 離線回放

機器手使用相鄰的 `../../Lib/XM430_STM_Library`，驗證版本為 `96eeeee`。Keil 工程檔從 `MDK-ARM` 目錄解析，因此它的相對路徑會多一層 `../`。韌體建置排除兩個專案的 `tests` 目錄。

安裝附 newlib 的 Arm GNU Toolchain 與 Python。從機器手專案根目錄執行以下命令。若編譯器不在 PATH，兩個測試程式皆接受 `--cc` 加上執行檔的完整路徑。

```sh
python -m pip install unicorn==2.1.4 pyelftools==0.32
python tests/run_phase5.py
python ../../Lib/XM430_STM_Library/tests/run_arm.py
```

`test_control.c` 使用實際的控制排程、回饋換算、力投影和 XM430 通訊庫。模擬 HAL 提供時間、UART 事件和九軸回覆，測試計算函式會注入逾時與故障。涵蓋部分啟動失敗、CRC 錯誤、Alert、漏拍、時間回捲、CAN 故障通知、無效電流、停扭矩確認及故障鎖定。中斷延遲、CAN 硬體負載、機構與真實控制運算耗時仍需在板上測量。

## 啟動與上板條件

正式韌體開機會設定馬達並自動啟用扭矩。先固定機構、移除負載，準備獨立停機手段。原本 PA0 按鍵仍只記錄狀態。通訊失效時馬達可能保持前次輸出，停扭矩也可能使負載掉落。

1. 確認 TIM2 持續以 1 MHz 計數，TIM6 為 1,700 µs，CAN1 為 100 kbit/s，Keil 的堆疊保留 4 KiB。重新生成 CubeMX 後核對庫路徑與新增的來源檔。
2. `Hand_Prepare` 先執行唯讀探測。預設允許試用 Fast Sync Read，需全數支援且試讀成功。若要量測標準模式，將 `HAND_TRY_FAST_SYNC_READ` 設為 `false` 後重建。Fast 試讀失敗會鎖定，控制中不會重試。
3. 啟動時所有軸須已關閉扭矩、限流值有效、Drive Mode 的 Torque On by Goal Update 位元為零。僅在有差異時設定電流模式及 Return Delay Time，逐軸讀回設定與零電流目標。參考 [ROBOTIS XM430 控制表](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/#operating-mode11)。若零目標無法讀回，不會繼續啟動。
4. 逐軸確認扭矩啟用，等待完成後以新回饋重設濾波與觀測器初值，再啟動 TIM6。正常控制維持角度差分與低通濾波，`cur_vel_list` 另保留馬達回報的 rpm。
5. 用邏輯分析儀核對 TIM6 到期、USART6 TX、PD15 切向、最後一包回覆與寫入 TC。分別量測位置、力、混合模式與 CAN 高負載，檢查最壞耗時、漏拍與堆疊水位。模擬測試無法證明硬即時上限。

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
| `dxl.fastSyncRead` | 啟動驗證後使用的讀取方式 |
| `hand.sequence / consumed / completed / missed` | 預定輪次、已取走輪次、成功輪數及跳過輪數 |
| `hand.latenessUs / readUs / computeUs / writeUs / elapsedUs / maxElapsedUs` | 排程延遲、各段耗時、已執行部分耗時，以及跑到寫入階段的最長整輪耗時 |
| `hand.readDiag / writeDiag` | 該輪各自的交易結果。正常九軸讀取的 receivedMask 為 `0x01FF` |
| `hand.fault / result / faultDiag / startupId` | 首次鎖定原因、結果碼、鎖定時最近一筆交易與啟動時處理的軸。故障停扭矩不覆寫此快照 |
| `hand.torqueOnMask / stopAttempted / stopSent / torqueOffMask` | 啟動已確認的軸、是否嘗試停扭矩、是否送完群組停扭矩、已讀回扭矩關閉的軸 |
| `hand.hardwareStatusMask` | 有效的 `myServoList[i].HardwareErrorStatus` 遮罩。僅於 Alert 且嘗試停扭矩後讀取 |

故障後主迴圈不再產生正常命令。若前一筆傳輸需復原，先等待 DMA 停止及 UART 接收端連續安靜 6 ms，等待上限 15 ms，這兩個值也需實測。只有匯流排可用時才發送群組停扭矩，再逐軸讀回，必要時個別補送停扭矩。恢復通訊只用於故障處置。若 `torqueOffMask` 未達 `0x01FF`，無法確認所有軸已停扭矩。故障排除後須人工重設，不會自動重啟控制。
