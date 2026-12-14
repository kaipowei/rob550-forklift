# Event 3 一條龍操作介面:交接文件 v1 (2026-12-14)

讀者:Kaipo、接手的 Claude session。中文。
目的:把「比賽前準備到跑完」變成簡單、穩定、有效率的標準流程,今天 (12/13 晚到 12/14 凌晨) 遇到的錯誤都要能在開跑前排除。
開始前先讀:repo 的 `CLAUDE.md` (規則、斷點),本文件,`CHANGELOG.md` 最後 30 行。

## 1. 比賽規則 (550 網站 competition.html,頁面標示 2025-11-19,Kaipo 12/14 確認今年一樣)
- Event 3 Warehouse Challenge,400 分,**10 分鐘**。
- 紅箱 4 個、綠箱 4 個,編號成對 1-2、3-4、5-6、7-8。**每個箱子同時有兩種 tag**:單數 tag 在有叉槽的兩面,雙數 tag 在沒叉槽的兩面 (Kaipo 確認實驗室的箱子也是這樣)。
- **配對**:綠 k 組疊到紅 k 組上 (固定配對)。例:綠 3-4 疊到紅 3-4。
- 計分:疊成功 +100;沒疊上但同組兩箱有碰到 +50;只舉起不算。teleop 開近再自動叉扣 50%,全手動扣 75%。
- 起點:在紅箱區域內。可以先建圖 (slam_toolbox 不扣分)。**比賽前可以進場看箱子位置** (Kaipo 說的)。
- 時間估計 (推論):模擬器 2 組 168 s,4 組約 6 分鐘,餘裕不多。

## 2. Kaipo 的決定
1. **兩個介面,各司其職**:
   - 筆電網頁:選箱子數量 (哪幾組)、在 SLAM 地圖上自己擺放紅綠箱 (拖曳、旋轉),即時顯示進場點能不能用,產生配置檔。
   - 車上終端機選單 (一個 python 程式):更新、叉車、建圖、啟動、檢查、起點、比賽、停止。
   - 原因:網頁控制車要多一個車上伺服器,比賽前多一個會壞的東西。
2. 測試時只會有兩組:3-4 和 7-8 (各一紅一綠)。
3. 叉車通訊錯誤 (`Incorrect status packet`) **直接忽略** (event3_run_v4 已做),但要列進比賽前檢查項目。
4. 用我們自己的開車邏輯 (A* 轉折點 + 原地轉 + 鎖頭直走) 和 **Atman 的 MCL** (`LOC_WS=~/atman_ws/install/setup.bash`)。不用 Atman 的 RPP、韌體、模擬器。
5. 任何新行為都做成新版本檔案,舊版不動;改 code 前先給 Kaipo 短提案,等 yes。

## 3. 今天遇到的錯誤 (介面要在開跑前擋下來)
| # | 現象 | 原因 | 介面怎麼處理 |
|---|---|---|---|
| 1 | `start_nav_pipeline_v1.sh: No such file` | 車上沒 `git pull` | 選單「更新」:pull 並印出版本 (commit) |
| 2 | 節點重複 | 舊節點沒關 | 「啟動」先 stop,確認都關掉 |
| 3 | `sllidar_node ... SL_RESULT_OPERATION_TIMEOUT`、`process has died` (lidar 有轉,但驅動連不上) | 啟動時 USB 逾時 (推論:剛 stop 就 start,或電壓) | 檢查 `/scan` > 5 Hz;沒有就重開 bringup 再檢查 |
| 4 | `"map" ... does not exist` (init 之後) | 新程式只等 1 s 找 TF;MCL 也要先有起點和 scan 才發 map | 已修:`goto_test_v2.wait_map` 最多等 10 s。init 後確認 `where` |
| 5 | `not calibrated since power-up` | 叉車馬達斷電過 (推論:電池) | 檢查校正 LED (forklift_v5 `_check_cal`),沒校正就帶做 calibrate |
| 6 | `read 132 failed 5 times` | 叉車通訊,apriltag 開著時常見 | v4 已忽略 (重送 3 次後繼續);檢查項目:讀 20 次算失敗率 |
| 7 | 電池 (推論) | lidar 逾時 + 馬達斷電 + 通訊失敗同一晚 | 檢查印出電池電壓 (`/mbot/...` 或 forklift `_read(ADDR_VOLTAGE)` 是馬達電壓,先查有哪個 topic) |
| 8 | `tag not visible` (配置檔 8、4 對調;5 換成 3) | 配置檔和現場不一致 | 網頁改配置很快;找不到 tag 時印出「要找 X,看到 Y」;檢查列出箱子清單讓 Kaipo 對照 |
| 9 | `AttributeError: 'Run' object has no attribute 'slant'`、`maximum recursion depth` | 我寫的 bug (沒在模擬器覆蓋到的路徑:相機、叉車) | 新版先在模擬器跑完整場;叉車與相機路徑用假物件做單元測試 |
| 10 | 用手搬車後 MCL 位置錯 | MCL 不知道車被搬 | 每次開跑前 init + where,選單強制 |
| 11 | 貼上的指令帶到中文句號、斷行 | 手貼長指令 | 選單取代長指令 |
| 12 | 起點 init 之後 `where` 正常,但跑一陣子停在 `no room to back up` | 規劃地圖裡被叉起的箱子還在 | v2 已修 (先沿插入線倒退,拿掉已叉起的箱子) |

## 4. 現在可用的程式 (2026-12-14 00:30)
| 檔案 | 狀態 | 用途 |
|---|---|---|
| `start_nav_pipeline_v1.sh <map_base>` | GOOD (robot) | bringup、/map 與 /map_plan 兩個 map_server、MCL (`LOC_WS=` 選 Atman 的)、navigation_node (只當 A*)。`TAGS=1` 加 apriltag。log 在 `~/pipeline_logs/latest/` (1_bringup、5_localization、6_navigation...) |
| `stop_nav_pipeline_v1.sh` | GOOD | 全部停 |
| `goto_test_v2.py init X Y YAW / where / go` | GOOD (sim) | 設起點、看 MCL 位姿、開到某點 |
| `event3_run_v4.py <layout> [--pairs 3:4 ...] [--carrying] [--back-first 0.21] [--sim]` | 叉車修正後 robot 未完整跑完 | 整場:goto 進場點 → stack_test align/insert → carry → 倒出 → goto → stack/release → 倒出。v3 起 goto 較快 |
| `stack_test_v10_1.py` | GOOD (v10 3/3) | 相機對正、插入的 Runner;event3_run 繼承它 |
| `forklift_v5.py calibrate / move <name> / status` | GOOD | 叉車;高度 bottom 0、insert 6、carry 25、stack 140、release 125 mm |
| `teleop_v1.py` | GOOD | 鍵盤遙控 (i , j l k),建圖時用 |
| `sim/map_sim_v1.py <layout> --start x y yaw` | GOOD | 筆電 ROS 假車 (完美定位,沒相機、沒叉車),碰撞檢查 |
| `sim/layout_v1.py <layout>` | GOOD | 由配置檔產生 `<map>_plan.pgm` (SLAM + 箱子,給 A*),印出每個進場點的空間,畫 png |
| `sim/hand_map_v1.py` | GOOD | 手畫地圖對齊 SLAM 地圖 |
| `maps/event3_slam_v1.*` | DATA | 真場地 SLAM 地圖,原點 = 建圖起點 (車放回那裡 init 0 0 0) |
| `maps/event3_layout_v4.yaml` 和 `v3_1.yaml` | DATA | 內容相同 (兩個 session 各做一份):綠 3 (左上房間)、綠 7、紅 4 (上牆)、紅 8 (右牆),配對 3→4、7→8 |

模擬測試 (筆電,隔離 ROS):`ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`,開 map_sim + `ros2 run mbot_nav navigation_node --ros-args -p pose_source:=tf -r /map:=/map_plan` + `event3_run_v4.py <layout> --sim`。叉車模組在筆電要 stub (dynamixel_sdk、mbot_servo_library)。**注意**:殺舊程序時不要把 pkill 的 pattern 寫在 Bash 指令字串裡 (會殺到自己),寫成腳本檔或用 PID;開新模擬前確認舊的 map_sim 都關了 (兩個同時跑會亂)。

## 5. 現在的配置檔格式 (v1 到 v4) 和要改的地方
現在:`crates: [{tag, x, y, yaw_deg}]` (tag = 要對正的那一面的 tag 編號,yaw = 那一面朝向),`pairs: [[pick_tag, place_tag]]`,`entry_d: {tag: m}`。規則寫死「單數拿、雙數放」。
要改成 (提案,未與 Kaipo 定案細節):
- `boxes: [{color: green|red, pair: 1|3|5|7, x, y, yaw_deg}]`,yaw = 有叉槽 (單數 tag) 那一面的朝向。
- 配對自動:綠 k → 紅 k。順序用總路徑最短 (或 `--pairs` 指定)。
- 拿綠箱:兩個單數面選一個 (空間大、A* 到得了)。放紅箱:四面都可 (單數或雙數 tag),選最好的一面。要對正的 tag 編號由面決定 (單數面 = k,雙數面 = k+1)。
- 進場距離:房間內 0.28 到 0.30 m,開放區 0.45 m;進場點離障礙至少 0.21 m (A* inflation 0.20 m)。

## 6. 建議做的順序
1. 配置檔新格式 + `event3_run_v5.py` (正確規則、選面、找不到 tag 時印出看到哪些 tag)。模擬器跑完整場 + 叉車/相機假物件單元測試。
2. 車上選單 `event3_menu_v1.py` + 檢查 `preflight_v1.py` (第 3 節全部)。每項印 OK / FAIL 和怎麼修;全部 OK 才能開跑,保留 `--skip-check`。
3. 筆電網頁 `layout_editor_v1.html` (單一 html,本機開,讀地圖 png 與 yaml 參數;選組數、拖曳旋轉、顯示進場點與空間、下載 yaml)。
4. 比賽當天流程文件 (一頁):建圖 → 網頁擺箱子 → push → 車上選單 更新、啟動、檢查、起點、比賽。

## 7. 規則提醒 (repo CLAUDE.md 有完整版)
- 繁體中文回答;技術名詞加簡單解釋;不用長破折號。
- 改 code 前先短提案 (檔案、函式、改什麼、為什麼),等 Kaipo yes;寫出檔名、函式名、新行號。
- 任何會讓車輪或叉車動的指令,執行前都要說清楚並由 Kaipo 自己在車上跑;Claude 不能 ssh。
- 新版本 = 新檔案,`CHANGELOG.md` 加一行 (status 先 UNTESTED)。commit 訊息不加 Co-Authored-By;push 前問 Kaipo。
- 同時有兩個 session:這個交接出去的 session 只做新介面檔案;另一個 session 陪 Kaipo 跑真車、修 v4。改之前先 `git pull`。
- 給指令用 code block,一段可直接貼;不要帶中文標點。

## 8. 還沒解決 / 不確定
- 5 號 (現在的綠 3) 的位置是推估,下一趟看 log 的 `face in map` 再修。
- 電池電壓要從哪個 topic 讀:沒查。
- 叉尖從箱子背面凸出約 1 cm,模擬器在靠牆的箱子會報碰觸;真車放 4、8 都正常 (推論:SLAM 牆畫太厚)。
- 起點未知時的全域定位:沒做 (比賽在紅箱區出發,建圖起點可以先標記)。
