# rob550-forklift:Event 3 開發 (CLAUDE.md v2, 2026-12-13)

給 Kaipo 和 Claude (筆電與車上)。用繁體中文回答。
Event 3 (叉車疊箱) 的所有開發都在這個 repo。上層 `Botlab/CLAUDE.md` 也會一起載入,那份只管課程整體 (CP、考試、工時)。
舊版 v1 (insert_test v7 時期) 的內容已搬到 `docs/insert_test_dev_log_v1.md`,沒有刪任何東西。

## 每個 session 開始時
1. 讀下面的「斷點」。Event 3 進度以這裡為準,不要從記憶檔或 Botlab 的 CLAUDE.md 找。
2. 筆電跑 `git pull --ff-only` 和 `git status -sb`,確認和 GitHub 一致。
3. 要細節時才讀對應的 dev log。

## 文件地圖 (一個主題只有一個家)
| 檔案 | 讀者 | 語言 | 內容 | 什麼時候更新 |
|---|---|---|---|---|
| `CLAUDE.md` | Kaipo、Claude | 中文 | 規則、斷點 | 每次收工覆蓋「斷點」 |
| `docs/stack_test_dev_log_v1.md` | Kaipo、Claude | 中文 | camera + odom 疊箱:過程、每版結果、未解問題、執行指令 | 這條線有進展時往下加 |
| `docs/insert_test_dev_log_v1.md` | Kaipo、Claude | 中文 | map + A* 插入 (insert_test v1 到 v8)、RTR 已知問題 | 這條線有進展時 |
| `docs/sim_status_v1.md` | 隊友 (Atman)、Kaipo | 英文 | 模擬器:架構、完成、卡住、sim-to-real 清單 | 模擬器有進展時 |
| `README.md` | 隊友 | 英文 | 目錄:每支程式做什麼、現在該用哪一版、怎麼跑 | 「目前版本」換了的時候 |
| `FORKLIFT_README.md` | 隊友 | 英文 | 叉車驅動與校正 | 叉車程式改了的時候 |
| `CHANGELOG.md` | 所有人 | 英文 | 每個版本一行:version、status、what、why | 每個新版本 |

新文件的規則:給隊友看的用英文,只有 Kaipo 和 Claude 看的用中文。Event 3 文件只放在這個 repo,不要放 Botlab 根目錄或記憶檔。dev log 太長時開 v2,舊的不動。

## 斷點 (每次 /session-close 覆蓋這一節,只寫「現在」)
最後更新:2026-12-15 (A、B 由模擬器 session 更新)。比賽一週內 (Kaipo 12/12 說的),Report 12/18。

**A. 整場 (MCL + A* + 自寫開車 + stack_test 對正,`event3_run`)**:真車好版本 v9 (tag `event3-v9-good`):12/14 4 組 4/4,568 s (比賽限時 10 分鐘,餘裕約 30 s)。12/15:v10 (0.40 m/s) 真車「還行」(Kaipo 說箱子位置沒差太多時),v11 (倒向待命點)、v12 (緩煞車,Kaipo 跑過「沒問題」,不確定 v11 脫困有沒有啟動)。選單預設 `VERSION = 12`,退回改 9 或 10。全部過程與數據在 `docs/event3_run_dev_log_v1.md` 第 8 節。
- 已知問題:**角落箱 (`G3`、`G7`) 實體偏離網頁 > 約 2 cm 時退出可能 `no path`**(v10 真車發生,v11 修偏 > 4 cm 的情況,2 到 4 cm 朝牆仍有缺口)。脫困大批模擬 (dev log 8.6):`G7` 到得了退出的案例,v10 找到路 3/9,v11 10/10,v12 12/12;箱子偏超過約 6 cm 時,失敗在對正與插入,不在退出。
- 待決定:v13 通用脫困 (叫 A* 前離障礙 < 21 cm 就先移到安全點,dev log 8.4);緩煞車 `DECEL` 0.10 要不要改 0.15 (省約 14 s);箱子四面 tag 是否同號 (沒改 `Box.faces`);網頁 `R1` yaw 改 -148;順序 3 5 7 1。
- 對正常要 2 到 4 輪。紅箱進場點 0.45 m 第 1 輪法線角錯 7 到 9 度,提案 entry_d 改 0.30 m,Kaipo 說先緩緩。
- 手動調速:goto 用 `--v`、`--kv`、`--settle`;對正、插入、轉向在 `stack_test_v10_1.py` 第 79 到 88 行 (要改就複製成 v10_2)。

**B. 模擬器**:MuJoCo 版 `sim/mj/run_v1.sh` (真 MCL + 真 A* + 假相機,可同時開多個,`SIM_LABEL` 在視窗標版本) 已用來測 v5 到 v12,完整四組約 470 到 560 s (真車 568 s);純 Python `sim/sim2d_v3.py` 與 ROS 版 `rob550_sim` (步驟 A、B) 也在。模擬沒有打滑、煞車慣性,箱子滑不滑只能真車看。
- 卡住 (ROS 版):模擬裡 slam_toolbox 只吃第一圈掃描。比賽用 slam_toolbox 還是 `mbot_slam slam_node` 還沒決定。細節在 `docs/sim_status_v1.md`。

**C. 一條龍操作介面 (另一個 session 在做)**:交接文件 `docs/match_ui_handoff_v1.md`。已有 (大多 UNTESTED):`event3_plan_v1` (新配置格式、選面、順序)、`event3_run_v5` (sim 183 s 兩組)、`event3_menu_v1`、`event3_preflight_v1`、`event3_drive_v1`、`sim/map_sim_v2` (假相機)、`maps/event3_layout_v5.yaml`。
- 待測 edge case (Kaipo 12/14 畫的圖):左上房間兩個綠箱一前一後 (要先拿前面的)、房間正中央的綠箱 (叉槽朝左右,進場點可能不到 0.21 m)、紅箱在空地中間 (四面可放)。

**硬體**:12/13 晚 lidar 啟動逾時 1 次、叉車馬達斷電 1 次、叉車通訊連續失敗 (推論:電池)。下次先充電,開機後重新 calibrate 叉車。

**D. 可能要做 Event 2 (巡邏:探索、AprilTag、未知起點)**:Kaipo 12/15 說可能需要做,他認為用現有東西很快能做完 (他的判斷,未驗證)。可用:MCL、A*、自寫 /cmd_vel 開車、AprilTag 偵測。還沒有:frontier 探索、未知起點定位。規則與分數以課程頁面為準,還沒讀。

**下次第一件事**:繼續一條龍介面,在模擬器測上面的 edge case,再上真車用選單跑。

## 開發流程
1. **筆電**:`git pull`。要改行為就複製成新版本 (例如 `stack_test_v10.py` 複製成 `stack_test_v11.py`),舊版不動。
2. 改之前先給短提案,等 Kaipo 同意。改動要小,一版只驗證一件事。
3. 靜態檢查:`python3 -m py_compile <檔案>` (shell script 用 `bash -n`)。筆電沒有車,不能實測 (模擬器可以的話先在模擬器跑)。
4. 在 `CHANGELOG.md` 加一行:`version | status | what changed | why`,status 先寫 `UNTESTED`。
5. commit、push 之前先問 Kaipo。commit 訊息不加 Co-Authored-By。
6. **車上**:`cd ~/forklift && git pull --ff-only`。車上不直接改 code。
7. Kaipo 自己跑,把終端機輸出貼回筆電。status 改成 `GOOD` 或 `BROKEN`,寫下實際現象 (叉子、箱子)。

新版本要跟著改:檔案開頭說明、node 名稱、log 資料夾名稱、錯誤訊息裡的版本號。

不進 git (見 `.gitignore`):`__pycache__/`、`forklift_cal.json` (每次上電都會重寫)、`forklift_heights.json` (每台車不同,只存在車上)、log、csv。

## 安全與工作規則
- 任何會讓車輪或叉車動的指令,執行前先問,每次都要問。
- 不刷韌體。不猜;推論要標明是推論。
- Kaipo 手動測試時,不要 stop、start、restart 任何節點。
- 指令給可直接貼的一整段;回報盡量一步一行。
- repo 保持私人。不要把每台車的半徑、校正值寫進 main 當成共用值。

## 外部相依 (不在這個 repo)
- 車上 `~/mbot_ws`:bringup、slam_toolbox、apriltag、`mbot_interfaces`。
- 車上 `~/mbot_ros_labs` (git repo 在 `src/`,branch `kaipo-branch`):`navigation_node`、`controller_node`。
- **車上有未 commit 的修改**:`mbot_nav/src/navigation_node.cpp` 第 178 行的 `planPath();` 被註解掉 (拿掉每秒重新規劃);還有只在車上的 commit e9b535b (刪點後重算 heading)。筆電的 `mbot_nav` 沒有這兩個。
- micro-ROS agent 是系統服務;tag 設定 Custom48h12、邊長 0.054 m (實物尺寸沒量過)。
- 筆電:ROS 2 Jazzy 已裝;模擬 workspace `~/rob550_sim_ws`,用 `bash sim/ros/build_v1.sh` 編譯。

## 操作陷阱 (所有腳本通用)
- 用手搬車後一定要整套重開,否則 map 位置停在舊處。
- `/waypoints` 是 transient_local:只重啟 controller 會重走舊路徑。
- `start_pipeline.sh` 這類腳本用 `pkill -f`,也會關掉手動開的同名節點。
- 叉車馬達在 apriltag 開著時通訊常失敗,要用有重試的 `forklift_v5.py`。
- Foxglove 不顯示地圖 (`/map`、`/tf` 正常),暫不處理。

## Session close 設定
在這個資料夾打 `/session-close` 時,通用 skill 讀這一節 (這一節優先於 skill 的預設)。
- repo:只有這個 repo。
- 收工要做:
  1. 覆蓋上面的「斷點」(只寫現在,舊的不保留;過程寫進 dev log)。
  2. 這次的發現與數據,往下加到對應的 dev log。
  3. 換了「目前版本」就更新 `README.md` 的版本表;新版本在 `CHANGELOG.md` 加一行。
  4. 工時加一行到 `Botlab/CLAUDE.md` 的「工時紀錄」(整個課程只記一個地方)。
  5. commit 訊息不加 Co-Authored-By。push 要問 Kaipo (車上靠 pull 拿 code,不 push 車上就拿不到)。
- 同時開兩個 session 時:每個 session 只改「斷點」裡自己那一條 (A、B 或 C) 和自己的 dev log;改之前先 `git pull`。
- 小提醒清單:車的電池、叉車要不要重新 calibrate、有沒有 push。
