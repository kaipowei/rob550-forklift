# Event 3 整場 (event3_run) 開發紀錄 v1

讀者:Kaipo、Claude。中文。範圍:從 SLAM 地圖、MCL 定位、A* 加自寫開車,到交給 stack_test 對正插入,倒出,再到下一個箱子。
相關:`docs/stack_test_dev_log_v1.md` (箱子前的對正)、`docs/match_ui_handoff_v1.md` (一條龍介面與錯誤清單)。

## 1. 架構 (2026-12-13 決定)
- 只有 `event3_run_vN.py` 發 `/cmd_vel`,不開 controller_node。背景用 `start_nav_pipeline_v1.sh`:bringup、兩個 map_server (`/map` 給 MCL,`/map_plan` = SLAM + 箱子給 A*)、MCL (`LOC_WS=~/atman_ws/install/setup.bash` 用 Atman 的)、navigation_node 只當 A* (`/goal_pose` 進,`/waypoints` 出)。`TAGS=1` 加 apriltag。
- GOTO:A* 轉折點,每段「原地轉 + 鎖頭直走」(stack_test 的 rotate_to、drive),每到一點用 MCL 位姿重算下一段。
- 進場點:tag 面沿法線 entry_d (房間 0.28 到 0.30 m,開放區 0.45 m),朝向 tag;之後交給 stack_test 的 align、insert。
- EXIT:先沿插入線直退到離 tag 0.30 m,再在地圖上往後找第一個離障礙 0.22 m 以上的點 (原地轉掃過半徑約 0.20 m)。
- Kaipo 決定:用自己的開車邏輯和 Atman 的 MCL;不用 Atman 的 RPP、韌體、模擬器。

## 2. 地圖與配置
- `maps/event3_slam_v1`:teleop + slam_toolbox 開很快建的,牆 4 到 8 cm 厚,有些板子被撞歪。原點 = 建圖起點,跑之前車放回那裡 `init 0 0 0`。
- 配置檔演進:v1 Kaipo 在地圖圖片上畫 (5、7 綠;8、4 紅);v2 紅 4、8 對調 (車在上牆看到的是 4);v3 用相機量到的 tag 位置 (log 的 `face in map`) 修正 4、7、8,8 其實轉了 10°;v4 (= 另一個 session 的 v3_1) 左上房間換成綠 3/4,配對 3->4、7->8 (照比賽規則)。
- 相機 + MCL 量到的 tag 面 vs 配置檔差:v2 時 1.2、4.9、6.5 cm;v3 之後綠 3 只差 1.9 cm,第一次量的 D 從 41 cm (設計 30) 變成 29 cm。

## 3. 每一版與真車結果
| 版本 | 改動 | 真車結果 |
|---|---|---|
| v1 | 第一版整場 | align 當掉 (`slant` 沒設,stack_test 的 main 才設);修好後 pick 5 成功,EXIT `no room to back up` |
| v2 | EXIT 先沿插入線直退;叉起的箱子從障礙拿掉;`--carrying`、`--back-first`;log tag 在 map 的位置 | 接續跑:配置檔 tag 錯 (8 其實是 4) 停下;改 v2 配置後跑完,align 常 3 到 4 輪 |
| v3 | goto 加速:`--v 0.20`、`--kv 3.0`、`--settle 0.2` | sim 整場 222 s -> 168 s;真車 goto 5 號 39 s -> 29 s;停在叉車 `read 132 failed 5 times` |
| v4 | 叉車通訊錯誤不中斷 (重送 3 次再繼續);啟動等 TF map 最多 10 s (goto_test_v2.wait_map) | 第一版 fork_go 呼叫自己 (遞迴,我的 bug,修好);之後**完整跑完 3->4、7->8** |

## 4. 對正為什麼要 2 到 4 輪 (12/14 數據)
| 箱子 | 第 1 輪 D | 第 1 輪法線 | 後面法線 | 差 | 輪數 |
|---|---|---|---|---|---|
| 綠 3 | 27.9 cm | 6.2° | 5.6° | 0.6° | 2 |
| 紅 4 | 45.4 cm | -123.4° | 約 -132° | 約 9° | 4 |
| 綠 7 | 28.7 cm | 4.3° | 4.3° | 0° | 3 (第 2 輪側偏 0.6 cm,標準 0.5,差 1 mm) |
| 紅 8 | 43.4 cm | 147.0° | 約 154° | 約 7° | 3 |
- tag 位置每輪只差幾 mm,不穩的是法線角度,而且遠的時候才不穩。第 2 輪側偏 = 第 1 輪角度誤差造成:$0.30 \sin(9.4^\circ) \approx 4.9$ cm (實測 4.6)。
- 「角度多輪平均」沒用 (問題在第 1 輪,還沒有別輪可平均)。
- 提案 (未做,Kaipo 說先緩緩):紅箱 entry_d 0.45 -> 0.30 m (進場點空間 0.30 m,大於 A* 0.21)。側偏標準 0.5 -> 0.7 cm 不建議 (叉子每邊 2 到 3.5 mm)。

## 5. 速度在哪裡調
- goto:`event3_run_v4.py` 參數 `--v` (直線最高速,0.20)、`--kv` (減速係數,3.0)、`--settle` (停下後等 MCL,0.2 s)。
- 對正、插入、轉向、叉子:`stack_test_v10_1.py` 第 79 到 88 行 (`V_MAX` 0.12、`V_SLOT` 0.08、`W_MAX` 0.9、`ACCEL` 0.2、`FORK_SPEED` 60)。要改就複製成 v10_2 並改 event3_run 的 import。

## 6. 學到的事
- lidar 在轉不代表驅動連上:`1_bringup.log` 有 `SL_RESULT_OPERATION_TIMEOUT` 和 `process has died` 時,`/scan` 沒資料,MCL 不發 map。
- 新程式啟動要等 TF,固定 1 s 有時不夠。
- 只在 sim 跑過的 code,相機和叉車路徑沒覆蓋到 (slant、遞迴兩個 bug 都在那裡),要用假物件測。
- 配置檔和現場不一致是最常見的失敗,找不到 tag 時要印出看到哪些 tag。
- 同一晚 lidar 逾時、叉車斷電、通訊失敗,推論電池,沒量電壓。

## 7. 執行 (v4,目前真車版)
```bash
cd ~/forklift && git pull --ff-only && python3 forklift_v5.py move insert
~/forklift/stop_nav_pipeline_v1.sh; sleep 5; TAGS=1 LOC_WS=~/atman_ws/install/setup.bash ~/forklift/start_nav_pipeline_v1.sh ~/forklift/maps/event3_slam_v1
timeout 6 ros2 topic hz /scan
python3 goto_test_v2.py init 0 0 0 && python3 goto_test_v2.py where && python3 event3_run_v4.py maps/event3_layout_v4.yaml
```
log:`~/pipeline_logs/latest/event3_v4_<time>/steps.txt`。
