# insert_test 開發紀錄 (map + A* 開到 tag 前再插入,v1 到 v8)

從舊版 CLAUDE.md (2026-12-12,車上 Claude 寫) 原封搬過來,沒改內容。v8 (直線無障礙時跳過 A*) 的結果見 CHANGELOG.md。推論:最新的插入與疊箱開發改走 stack_test (camera + odom,見 stack_test_dev_log_v1.md)。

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
