# slot_mux

1本の CAN バスに乗っている基板ごとの指令を集め、ros2can に送る24スロットの1枚にまとめるパッケージ。
基板ごとの担当ノードが送ってきた配列を、node の順に**つなげるだけ**(単純連結)。

> **状態 (2026-12-01)**: 作成中。ノードは起動して `serial_tx_[ID]` を一定周期で送るところまで動く。
> 各基板のトピックはまだ受け取っていないので、今は**全スロット0**が流れる。
> 「予定」と書いたものは、まだ作っていない。

## なぜ必要か

ros2can は、マイコン1台 (`DEVICE_ID`) につき `serial_tx_[ID]` で **int16 × 24 の配列を1枚まるごと** 受け取り、
最後に届いた1枚をそのままマイコンへ送る。
RRST の既存パッケージ (`esc_ctrl` など) は、「1台のマイコンを使うノードは1つだけ」という前提で、24個まるごとを送っている。

桜凰は、1本の CAN バスに足回りの基板と機構の基板が乗る。それぞれのノードが24個まるごとを送ると、
後から届いたほうで前の値が上書きされる (ros2can の AGENTS.md にも実際の事例がある)。

```
omuni_teleop が送る:  [MD1, MD2, MD3, MD4, 0,      0, ...]  ← 機構の場所は 0
機構ノードが送る:     [0,   0,   0,   0,   サーボ, 0, ...]  ← 足回りの場所は 0
→ 2枚が交互に届くたびに、足回りが止まったり動いたりする
```

slot_mux は、基板ごとのトピックを受け取って1枚につなげ、`serial_tx_[ID]` を送る**ただ1つのノード**になる。
CAN ホストのマイコンが「24個 → 基板ごと」に切り分けて配っているのと、ちょうど逆のことを PC 側でする。

### slot_mux でも防げない上書き合戦

slot_mux が解決するのは**基板どうし**の上書きだけ。次の2つは slot_mux の外で起きるので、ルールで防ぐ。

| 起きること | ルール |
|:---|:---|
| slot_mux を通らずに `serial_tx_[ID]` へ直接送るノード (`esc_ctrl`、ros2can の GUI など) がいると、slot_mux の1枚が上書きされる | `serial_tx_[ID]` に送るのは slot_mux だけ |
| 同じ基板のトピックに2つのノードが送ると、slot_mux の中の箱 (基板ごとに1つ) を取り合う | 1枚の基板を担当するノードは1つだけ |

### 基板ごとのタイムアウト (予定)

担当ノードが落ちたとき、その基板の分だけを止める。止め方は基板ごとに選ぶ。

| 止め方 | 動き | 使う基板 |
|:---|:---|:---|
| `zero` | 0 にする | モータードライバ (MD)。0 = 停止 |
| `hold` | 最後の値を保つ | サーボ・電磁弁。0 にするとサーボが0度へ動き、弁が閉じるため |

ros2can にも PC 側の `tx_watchdog_sec` (既定は無効) があるが、これは `serial_tx_[ID]` 全体が途切れたときに
**全スロットを0にする**もので、サーボまで0度に動いてしまう。基板ごとに止め方を変えたいので、slot_mux 側で持つ。

## 全体の中での位置

```
omuni_teleop        →  Sakuraou_foot/tx (5個) ─┐
機構ノード (dice)   →  Sakuraou_dice/tx (5個) ─┤ (予定)
                                               ↓
                                           slot_mux
                                               ↓ serial_tx_101 (24個)
ros2can (PC) ⇔ USB ⇔ 足回り基板 (CANホスト, node0) ⇔ CAN ⇔ dice 基板 (node1)
                                               ↓
                             serial_rx_101_unwrapped (24個) → 各ノードが直接読む
```

- **TX (PC → マイコン) だけを扱う。** RX (マイコン → PC) は slot_mux を通さない。
  各ノードは ros2can の `serial_rx_[ID]_unwrapped` を直接読む (エンコーダの折り返し処理も ros2can が済ませている)。

## スロットの区切り方

区切り方を決めているのはマイコンのファーム (`config.hpp` の `CAN_NODE_COUNT` / `CAN_SLOTS_PER_NODE`)。
slot_mux の設定は、ファームに合わせる。

- 1フレームは int16 × 24 で固定
- `グローバル index = node_index × slots_per_node + local`
- `node_index = (CAN_ID % 100) - 1` (例: CAN_ID 101 = node0 = 足回り基板)
- 1本のバスの全基板は、同じスロット数でないといけない
- 使わない後ろのスロット (今の設定なら index 10〜23) は、いつも0
- TX と RX は別のスロット。同じ index を両方で使える

**ファームと設定がずれても、エラーにはならない。** 値が1つずれて別の基板に届く。
`boards` の数と `slots_per_node` は、必ずファームの `CAN_NODE_COUNT` / `CAN_SLOTS_PER_NODE` と同じにする。

## 基板を担当するノードを作る人へ

slot_mux の中身を知らなくても、次の約束を守れば作り始められる。

| 項目 | 約束 | 状態 |
|:---|:---|:---|
| 送り先 | `<基板名>/tx` (例: `Sakuraou_dice/tx`) | 予定 (受け取り側は未実装) |
| 型 | `std_msgs/msg/Int16MultiArray` | 決定 |
| 長さ | **ちょうど `slots_per_node` 個** (今は5個)。違う長さは捨てられ、その基板は前の値のまま | 決定 |
| 送る頻度 | 値が変わらなくても**送り続ける** (目安 10Hz 以上)。途切れるとタイムアウト扱いになる | 予定 (タイムアウトは未実装) |
| センサ値 | `serial_rx_101_unwrapped` の `index = node_index × 5 + local` を読む | 決定 |
| してはいけないこと | `serial_tx_101` に直接送らない | 決定 |

各 local 番号の意味 (どれがサーボで、どれが電磁弁か) は、基板のファームで決まる。
dice 基板のファーム (BOARD_VARIANT) はまだ決まっていないので、**local 番号はコードに直接書かず、
定数かパラメータに1か所にまとめておく**こと。

## パラメータ

`config/slot_mux.yaml` (ノード名 `slot_mux_node`)

| 名前 | 型 | 今の値 | 内容 |
|:---|:---|:---|:---|
| `device_id` | int | `101` | 送り先の `serial_tx_[ID]` |
| `slots_per_node` | int | `5` | 1基板あたりのスロット数。ファームの `CAN_SLOTS_PER_NODE` と同じにする |
| `boards` | string[] | `["Sakuraou_foot", "Sakuraou_dice"]` | 基板の名前を node 順に。数はファームの `CAN_NODE_COUNT` と同じにする |
| `publish_rate_hz` | double | `50.0` | `serial_tx_[ID]` を送る周期。0以下は起動時エラー |
| `timeout_modes` | string[] | `["zero", "hold"]` | 基板ごとの止め方 (予定。まだ読んでいない) |
| `timeout_sec` | double | `0.5` | タイムアウトまでの秒数 (予定。まだ読んでいない) |

`publish_rate_hz` は `double` で読むので、YAML には `50.0` のように小数で書く (`50` と書くと型が合わず起動時エラーになる)。

設定がおかしいとき (基板0枚、`boards` の数 × `slots_per_node` が24を超える、`publish_rate_hz` が0以下など) は、
**起動した瞬間に** `[FATAL] 起動に失敗しました: ...` を出して終了する。動いている最中は例外を投げない。

## 使い方

```bash
# 外側のワークスペースのルートで
cd ~/Robocon_RRST/rrst-ros2-ws-Harurobo27-Sakuraou
colcon build --packages-select slot_mux
source install/setup.bash
ros2 run slot_mux slot_mux_node --ros-args --params-file install/slot_mux/share/slot_mux/config/slot_mux.yaml
```

`--params-file` を付けないと `boards` が空になり、起動時エラーで止まる (正しい動き)。

確認は別のターミナルで。

```bash
ros2 topic echo /serial_tx_101   # 0 が24個流れる (各基板のトピックを受け取るまでは全部0)
ros2 topic hz /serial_tx_101     # だいたい publish_rate_hz になる
```

**実機につないで起動すると、全スロット0が送られる。** モーターは止まるが、**サーボは0度へ動く**。
`hold` のタイムアウト (予定) ができるまでは、サーボの基板をつないだまま起動しないこと。

## 中身

| ファイル | 内容 |
|:---|:---|
| `include/slot_mux/frame_setup.hpp` | `slot_mux::FrameSetup`。区切り方を持ち、配列をつなげる部品。ROS に依存しない |
| `src/slot_mux_node.cpp` | `SlotMuxNode`。パラメータを読み、`FrameSetup` で1枚にして一定周期で送る |
| `config/slot_mux.yaml` | 桜凰の設定 |

`FrameSetup` の関数

| 関数 | 内容 |
|:---|:---|
| `FrameSetup(node_count, slots_per_node)` | 区切り方を決める。0以下や合計24超えは例外 |
| `totalSlots()` | 使うスロットの数 (`node_count × slots_per_node`) |
| `returnSlotIndex(node_index, local)` | グローバル index を計算する。範囲外は例外 |
| `isValidBoardData(data)` | 長さが `slots_per_node` ちょうどかを調べる |
| `assembleFrame(boards)` | 基板ごとの配列をつなげて24個にする。長さが違う基板と、足りない基板の分は0のまま。例外は投げない |

## これから作るもの (予定)

| 段階 | 内容 |
|:---|:---|
| 2-3d | 基板ごとの `<基板名>/tx` を受け取る。長さが違えば WARN を出して捨てる |
| 2-4 | 基板ごとのタイムアウト (`timeout_sec`、`timeout_modes`)。起動時に `boards` と数が合うかを調べる |
| 2-6 | launch ファイル (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 付き) と実機での確認 |

この方式の前は、スロット1つずつに名前を付けて扱う「名前付きチャンネル」方式で作っていた。
仕組みが大きくなりすぎるため単純連結に変えた (2026-11-30)。前のコードは作者の手元のブランチ
`archive/named-channels` にある。

## ライセンス

Apache-2.0 (`LICENSE` 参照)
