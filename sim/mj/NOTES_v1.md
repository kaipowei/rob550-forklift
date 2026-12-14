# MuJoCo 模擬器筆記 (v1, 2026-12-14)

目的:在家確認各種箱子擺法,車能不能成功拿起並堆疊 (測 edge case)。

## 執行 (在 sim/mj)
    bash setup_v1.sh                 # 只要一次
    bash run_v1.sh demo              # 即時 3D 視窗,整場自己跑
    bash run_v1.sh                   # 開場景,自己下指令 (sim ../../goto_test_v2.py ...)
    /usr/bin/python3 batch_v1.py ../../maps/<layout>.yaml --trials 6 --jitter 3 8 --jobs 3

- `SPEED=2`:加快一倍。超過 2 轉向會過頭來回擺 (指令延遲跟著放大),真車沒有這現象。
- `LOC=ours`:改用我們的 MCL;預設是 Atman 的 (真車用的那套)。
- `compare_v1.py`:導航和對正的數字,和 `real_data_v1.txt` (真車輸出) 比。
- `make_layout_v1.py <arena yaml> <out>`:場地圖座標的箱子 -> 地圖座標的 layout。

## 題圖配置 (四組,2026-12-14)
- `layouts/fig_v1.yaml`:照圖。規劃器拒絕 G1、G7、R1 (離牆太近)。
- `layouts/fig_v1_moved.yaml`:G1 移 3 cm、G7 移 6 cm、R1 移 1 cm 後可規劃。順序 7 3 5 1。
- 2 倍速結果:四組都疊上,中心偏 0.1 到 0.6 cm,輕碰牆 2 次;74 次轉向沒有過頭。

## v6 (虛擬牆 + 貼牆箱子兩段式進場) 測試 2026-12-14
- 版本:`event3_run_v6.py` + `event3_plan_v2.py`;跑法 `RUN=event3_run_v6.py`,批次再加 `PLAN=event3_plan_v2`。
- 測試配置 `layouts/gate/` (含虛擬牆),9 個配置各 2 次:65/68 組疊上,撞牆 0 次。結果在 ~/pipeline_logs/mj_gate_v6b。
- 唯一失敗:yaw3 第 2 次,放完紅箱倒退時卡住 (原因未查)。
- 沒在真車跑過。新地圖沒有 `_align.yaml` 時,模擬器直接用地圖格子蓋牆 (`RAW_WALLS=1` 可強制)。

## 和真車比對 (真車數據:docs/event3_run_dev_log_v1.md)
| 項目 | 真車 | 模擬 | 備註 |
|---|---|---|---|
| 對正輪數 | 2 到 4 | 3 到 4 | 模擬的角度偏差是照真車數據調的,不算獨立驗證 |
| 紅箱第 2 輪側偏 | 4.6 cm | 1.5 到 5.3 cm | 同上 |
| 整場 3->4、7->8 | 跑完 | 跑完,兩組疊上 | 真車總時間沒記在筆電 |

## 還不可信的地方
- 叉子插入的容許誤差沒量過 (模擬用 CAD 幾何,箱子重 0.1 kg 是假設)。
- 沒有:輪子打滑、叉車通訊錯誤、lidar 移動變形、從影像偵測 tag (tag 位置由模型給)。
- 每台車的叉車高度在車上 (forklift_heights.json),模擬用預設值。
- 牆是把場地圖彎到貼合 SLAM 地圖,SLAM 地圖本身的誤差也一起進來。

## 下一步
- 把車上 ~/pipeline_logs 複製到筆電,逐段比對 goto 時間、轉向誤差、對正。
- 做 edge case 配置:房間裡兩個綠箱一前一後、房間中央的綠箱、空地中央的紅箱。
