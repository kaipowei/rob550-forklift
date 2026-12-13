# forklift:版本開發流程與已知問題

MBot(Pi 5、ROS 2 jazzy)開到 AprilTag 箱子前,把叉子插進叉槽。
狀態日期:2026-12-12。用繁體中文回答。

## 目前版本

| 檔案 | 用途 |
|---|---|
| `insert_test_v7.py` | 主程式:go_to_tag(40 cm)→ 量一次 tag → 插入 |
| `restart_pipeline_v1.sh` | 停掉並重開所有節點 |
| `forklift_v4.py` | 叉車升降(跟 v7 分開執行) |

車上執行(擺好車和箱子,叉子在插入高度):

```bash
~/forklift/restart_pipeline_v1.sh && source /opt/ros/jazzy/setup.bash && source ~/mbot_ws/install/setup.bash && cd ~/forklift && python3 insert_test_v7.py 3 0.086 --comp 0.03
```

車上的別名是 `rerun7`(在 `~/.bashrc`,不在 repo 裡)。
印出 `0 start` 後按 Enter 全自動跑完。Ctrl+C 停車,之後要整套重開。

參數:`tag`、`d`(最後 tag 面到車子中心,m)、`--comp`(多推的量,預設 0,目前用 0.03)、`--lateral-fix`(插入前先側向修正,預設關)。

### v7 最近 3 趟(map 換算值,不是實測)

| 時間 | 起點 角度 / 側偏 / 距離 | go_to_tag 後 | 插入後 角度差 / 側偏 / d |
|---|---|---|---|
| 17:57 | 9.2° / 10.6 cm / 66 cm | 3.8° / 3.3 cm | −0.6° / 0.3 cm / 0.070 m |
| 17:58 | 21.6° / 25.8 cm / 80 cm | 4.9° / 5.4 cm | −0.4° / 0.2 cm / 0.071 m |
| 17:59 | −13.0° / −8.7 cm / 68 cm | 2.4° / 2.7 cm | −0.4° / −0.1 cm / 0.071 m |

三趟程式都跑到 `done`。叉子實際有沒有插好、箱子有沒有被推動,**沒有記錄**。

## 版本開發流程

1. **筆電**:`git pull`。要改行為就複製成新版本(`insert_test_v7.py` → `insert_test_v8.py`),舊版不動。
2. 改之前先給短提案,等使用者同意。改動要小,一版只驗證一件事。
3. 靜態檢查:`python3 -m py_compile insert_test_v8.py`(shell script 用 `bash -n`)。筆電沒有車,不能實測。
4. 在 `CHANGELOG.md` 加一行:`version | status | what changed | why`,status 先寫 `UNTESTED`。
5. `git commit`、`git push`。
6. **車上**:`cd ~/forklift && git pull --ff-only`。車上不直接改 code。
7. 使用者自己跑,把終端機輸出貼回筆電。更新 status 為 `GOOD` / `BROKEN`,寫下實際現象(叉子、箱子)。

新版本要跟著改:檔案開頭說明、node 名稱、log 資料夾名稱 `insert_vN_*`、錯誤訊息裡的 `rerunN`。

不進 git:`__pycache__/`、`forklift_cal.json`(每次上電都會重寫)。
`forklift_heights.json`(教過的高度,每台車不同)也不進 git,只存在車上。

## 安全與工作規則

- 任何會讓車輪或叉車動的指令,執行前先問,每次都要問。
- 不刷韌體。不猜;推論要標明是推論。
- 使用者手動測試時,不要 stop/start/restart 任何節點。
- 指令給可直接貼的一整段;回報盡量一步一行。

## 外部相依(不在這個 repo)

- `~/mbot_ws`:bringup、slam_toolbox、apriltag、`mbot_interfaces`。
- `~/mbot_ros_labs`(git repo 在 `src/`,branch `kaipo-branch`):`navigation_node`、`controller_node`。
- **車上有未 commit 的修改**:`mbot_nav/src/navigation_node.cpp` 第 178 行的 `planPath();` 被註解掉(拿掉每秒重新規劃),備份 `.v0.bak`,已 `colcon build --packages-select mbot_nav`。v7 的第 1 步依賴它。
- micro-ROS agent 是系統服務;tag 設定 Custom48h12、邊長 0.054 m(實物尺寸沒量過)。

## 流程內部(v7)

1. 等 controller、TF `map->base_footprint`、navigation 就緒;量 tag(10 筆)。
2. 第 1 步:發 `/goal_pose`(經 A*),停在 tag 法線上 40 cm。
3. 插入:直接發一個點的 `Pose2DArray` 到 `/waypoints`(跳過 A*),目標 d − comp。
4. 停車條件:tag 看不到、3 秒內沒路徑、偏離「起點→目標」直線超過 4 cm、離目標超過 50 cm、單步超過 40 秒。停車時關掉 controller 並送零速 `/cmd_vel`。

log:`~/pipeline_logs/<時間>/insert_v7_*/` 有 `steps.txt`、`run.csv`(10 Hz)、`insert_lateral.csv`(5 Hz,相對 tag 法線)。

## 已知問題

### 未解決

| 問題 | 證據 | 現在怎麼處理 |
|---|---|---|
| RTR 少走約 2 cm(`dist_thresh_ = 0.02`) | 多趟量到 1.4–2.7 cm | `--comp` 補償 |
| 插入結果不穩定,有時插歪把箱子推走 | 使用者回報(v4–v5 期間);v7 三趟沒記錄實際結果 | 未解 |
| 不同視角量 tag 角度差 5–9° | 量測 | 原因未知:小 tag 估計 或 odom/SLAM 角度(推論) |
| 相機側偏和 map 側偏曾差約 4 cm | 一次量測 | 原因未知 |
| 插入時 RTR 先轉向目標「點」,插完再原地轉到目標角度,叉子在槽裡被扭 | code | go_to_tag 後角度大時注意 |
| 插入時沒有視覺回授(近距離看不到 tag) | log | 只能靠 map/odom |
| 小移動只有 odom:SLAM 要移動 10 cm 或轉 0.2 rad 才更新 | 設定檔 | 目視確認 |
| 重開後箱子前方多是未知格,A* 不走未知格(`occ < 0`),第 1 步可能沒路徑 | 一次量到線上 42 格有 35 格未知;造成之前失敗是推論 | 重跑;插入步驟已繞過 A* |
| tag 太遠太斜幾乎偵測不到 | 103 cm、29°:42 則只有 1 則 | 起點 60–80 cm、角度約 20° 內 |
| A* 離障礙物 20 cm 內不規劃,目標 < 15 cm 直接失敗 | code | 箱子在 /map 上沒出現(推論:比光達低) |

### 操作陷阱

- 用手搬車後**一定要整套重開**,否則 map 位置停在舊處。
- `/waypoints` 是 transient_local:**只重啟 controller 會重走舊路徑**。(早期「車亂跑」可能是這個,推論)
- RTR 對 2 cm 以內的目標不會動;幾公分的微調會先大角度轉向(4 cm 的目標曾轉 9°,2.6 cm 側移轉約 87°)。
- `go_to_tag_v1.py` 送出 goal 後常以 `no map->base_footprint` 結束(推論:`input()` 期間沒 spin);v3 起不再用它。
- `start_pipeline.sh` 腳本類用 `pkill -f`,也會關掉手動開的同名節點。
- Foxglove 不顯示地圖(`/map`、`/tf` 正常),暫不處理。

## 舊版本紀錄

| 版本 | 結果 |
|---|---|
| go_to_tag_v1.py | 可開到 40 cm;監看迴圈會報錯結束 |
| insert_test_v1.sh | 壞:`set -u` 讓 ROS setup 失敗 |
| insert_test_v2.sh | 可跑;每趟約 56 秒,大多在啟動 Python |
| v3.py | 單一程式較快;插入目標曾 A* 失敗;結束時 core dump |
| v4.py | 插入改直接發 `/waypoints`;修 core dump;controller 啟動競態 |
| v5.py | 反覆對正:在 ±5° 之間擺,越修越歪 |
| v6.py | 拿掉對正和側向修正;偏離檢查基準錯,插入一開始就被停 |
| v7.py | 偏離檢查改成「起點→目標」直線 |

曾確認成功(使用者回報)的一趟:go_to_tag → 側向修正 → 插入目標 d = 0.066(即 0.086 + 0.02 補償)。
