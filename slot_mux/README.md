# slot_mux

1本の CAN バスに乗っている基板ごとの指令を集めて、ros2can に送る24スロットの1枚にまとめるパッケージ。
基板ごとの担当ノードが送ってきた配列を、node の順に**つなげるだけ**(単純連結)。

> **状態 (2026-12-18)**: ノードは完成。基板ごとのトピックを受け取ってつなげ、基板ごとのタイムアウト
> (`zero` / `hold`) と launch ファイルまで動く。確認は `ros2 topic pub` / `echo` だけで、**実機ではまだ試していない**。

## なぜ必要か

ros2can は、マイコン1台 (`DEVICE_ID`) につき、`serial_tx_[ID]` で **int16 × 24 の配列を1枚まるごと**受け取る。
そして、最後に届いた1枚をそのままマイコンへ送る。
RRST の既存パッケージ (`esc_ctrl` など) は、「1台のマイコンを使うノードは1つだけ」という前提で、24個まるごとを送っている。

桜凰は、1本の CAN バスに足回りの基板と機構の基板が乗る。それぞれのノードが24個まるごとを送ると、
後から届いたほうで前の値が上書きされる (ros2can の AGENTS.md にも実際に起きた例がある)。

```
omuni_teleop が送る:  [MD1, MD2, MD3, MD4, 0,      0, ...]  ← 機構の場所は 0
機構ノードが送る:     [0,   0,   0,   0,   サーボ, 0, ...]  ← 足回りの場所は 0
→ 2枚が交互に届くたびに、足回りが止まったり動いたりする
```

slot_mux は、基板ごとのトピックを受け取って1枚につなげ、`serial_tx_[ID]` を送る**ただ1つのノード**になる。
CAN ホストのマイコンは「24個 → 基板ごと」に切り分けて配っている。slot_mux はそれと逆のことを PC 側でする。

### slot_mux でも防げない上書き合戦

slot_mux が解決するのは**基板どうし**の上書きだけ。次の2つは slot_mux の外で起きるので、ルールで防ぐ。

| 起きること | ルール |
|:---|:---|
| slot_mux を通らずに `serial_tx_[ID]` へ直接送るノード (`esc_ctrl`、ros2can の GUI など) がいると、slot_mux の1枚が上書きされる | `serial_tx_[ID]` に送るのは slot_mux だけ |
| 同じ基板のトピックに2つのノードが送ると、slot_mux の中の箱 (基板ごとに1つ) を取り合う | 1枚の基板を担当するノードは1つだけ |

### 基板ごとのタイムアウト

担当ノードが落ちたときに、その基板の分だけを止める。止め方は基板ごとに選ぶ。

| 止め方 | 動き | 使う基板 |
|:---|:---|:---|
| `zero` | 0 にする | モータードライバ (MD)。0 = 停止 |
| `hold` | 最後の値を保つ | サーボ・電磁弁。0 にするとサーボが0度へ動き、弁が閉じるため |

ros2can にも PC 側の `tx_watchdog_sec` (既定は無効) がある。でもこれは、`serial_tx_[ID]` 全体が途切れたときに
**全スロットを0にする**もので、サーボまで0度に動いてしまう。基板ごとに止め方を変えたいので、slot_mux 側で持つ。

動きの細かいところ:

- 最後に**正しい長さの**配列が届いてから `timeout_sec` を過ぎると、タイムアウトになる。
  調べるのは送信の周期ごとなので、実際に気づくのは最大で1周期 (50Hz なら 20ms) 遅れる。
- 長さが違って捨てた配列は「届いた」に数えない。長さ違いばかり届く基板は、タイムアウトになる。
- タイムアウトに入ったときに `WARN` を**1回だけ**出す (`○○_txが届かないので0にしました` /
  `○○_txが届かないので前回の値を保持します`)。
- また正しい配列が届くと、すぐにその値を使い、`INFO` (`○○_tx が復活しました`) を1回出す。
- `hold` は、担当ノードが戻ってくるまで**ずっと**最後の値を保つ。
- **一度も届いていない基板は0。** これは `hold` の基板も同じ (「最後の値」がまだ無いため)。

## 全体の中での位置

```
omuni_teleop        →  Sakuraou_foot_tx (5個) ─┐
機構ノード (dice)   →  Sakuraou_dice_tx (5個) ─┤
                                               ↓
                                           slot_mux
                                               ↓ serial_tx_101 (24個)
ros2can (PC) ⇔ USB ⇔ 足回り基板 (CANホスト, node0) ⇔ CAN ⇔ dice 基板 (node1)
                                               ↓
                             serial_rx_101_unwrapped (24個) → 各ノードが直接読む
```

- **TX (PC → マイコン) だけを扱う。** RX (マイコン → PC) は slot_mux を通さない。
  各ノードは ros2can の `serial_rx_[ID]_unwrapped` を直接読む (エンコーダの折り返し処理も ros2can が済ませている)。
  はじめは RX も基板ごとに切って配る予定だった (段階 2-5)。でも、ros2can の受信トピックは何種類もあり、
  全部を切って配ると slot_mux が大きくなるのでやめた。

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

slot_mux の中身を知らなくても、次の約束を守れば作れる。

| 項目 | 約束 |
|:---|:---|
| 送り先 | `<基板名>_tx` (例: `Sakuraou_dice_tx`)。`<基板名>` は `boards` に書いた名前 |
| 型 | `std_msgs/msg/Int16MultiArray` |
| 長さ | **ちょうど `slots_per_node` 個** (今は5個)。違う長さは捨てられ、その基板は前の値のまま。1秒に1回 WARN が出る |
| 送る頻度 | 値が変わらなくても**送り続ける** (目安 10Hz 以上)。`timeout_sec` (今は0.5秒) 途切れるとタイムアウトになる |
| センサ値 | `serial_rx_101_unwrapped` の `index = node_index × 5 + local` を読む |
| してはいけないこと | `serial_tx_101` に直接送らない。同じ基板のトピックに2つのノードから送らない |

各 local 番号の意味 (どれがサーボで、どれが電磁弁か) は、基板のファームで決まる。
dice 基板のファーム (BOARD_VARIANT) はまだ決まっていない。なので、**local 番号はコードに直接書かず、
定数かパラメータとして1か所にまとめておく**こと。

## パラメータ

`config/slot_mux.yaml` (ノード名 `slot_mux_node`)

| 名前 | 型 | 今の値 | 内容 |
|:---|:---|:---|:---|
| `device_id` | int | `101` | 送り先の `serial_tx_[ID]` |
| `slots_per_node` | int | `5` | 1基板あたりのスロット数。ファームの `CAN_SLOTS_PER_NODE` と同じにする |
| `boards` | string[] | `["Sakuraou_foot", "Sakuraou_dice"]` | 基板の名前を node 順に。数はファームの `CAN_NODE_COUNT` と同じにする |
| `timeout_modes` | string[] | `["zero", "hold"]` | 基板ごとの止め方。`boards` と同じ順・同じ数で、`"zero"` か `"hold"` |
| `timeout_sec` | double | `0.5` | 届かなくなってからタイムアウトにするまでの秒数 |
| `publish_rate_hz` | double | `50.0` | `serial_tx_[ID]` を送る周期 |

`timeout_sec` と `publish_rate_hz` は `double` で読む。なので YAML には `50.0` のように小数で書く
(`50` と書くと型が合わず、起動時エラーになる)。

設定がおかしいときは、**起動した瞬間に** `[FATAL] 起動に失敗しました: ...` を出して終了する。
動いている最中は例外を投げない。起動時エラーになるのは次のとき。

- `boards` が0枚、`slots_per_node` が0以下、`boards` の数 × `slots_per_node` が24を超える
- `publish_rate_hz` や `timeout_sec` が0以下
- `timeout_modes` の数が `boards` と違う、`"zero"` / `"hold"` 以外の値がある
- 型が違う (`50.0` のところに `50` と書いた、など)

**YAML のパラメータ名を書き間違えても、エラーにならない。** ROS は知らない名前を黙って無視し、
ノードは既定値で動く (たとえば `timeout_sec` を書き間違えると、0.5 秒で動く)。
`timeout_modes` は既定値が空なので、書き間違えると数が合わずに起動時エラーになる。

## 使い方

```bash
# ビルドは外側のワークスペースのルートで (内側のリポジトリの中でしない)
cd ~/Robocon_RRST/rrst-ros2-ws-Harurobo27-Sakuraou
colcon build --packages-select slot_mux
source install/setup.bash
ros2 launch slot_mux slot_mux.launch.py
```

launch ファイルは `config/slot_mux.yaml` を読み、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` を付けて起動する
(同じ Wi-Fi のほかの PC のトピックが混ざらないように。`robstride_ctrl` の launch にならった)。
そのため、**ほかのターミナル (ros2can、`ros2 topic` など) でも先に同じ export をしないと、slot_mux が見えない**。

```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /serial_tx_101   # 24個の配列が流れる
ros2 topic hz /serial_tx_101     # だいたい publish_rate_hz になる
```

launch を使わずに起動するときは、`--params-file` を付ける (付けないと `boards` が空で起動時エラーになる)。

```bash
ros2 run slot_mux slot_mux_node --ros-args --params-file install/slot_mux/share/slot_mux/config/slot_mux.yaml
```

### 機体なしで動きを確かめる

担当ノードのふりをして、`ros2 topic pub` で送る。

```bash
ros2 topic pub -r 10 /Sakuraou_foot_tx std_msgs/msg/Int16MultiArray "{data: [1,2,3,4,5]}"
ros2 topic pub -r 10 /Sakuraou_dice_tx std_msgs/msg/Int16MultiArray "{data: [6,7,8,9,10]}"
```

| すること | `serial_tx_101` | slot_mux のログ |
|:---|:---|:---|
| 両方送る | `[1,2,3,4,5, 6,7,8,9,10, 0, ...]` | なし |
| 両方 Ctrl+C で止める | `[0,0,0,0,0, 6,7,8,9,10, 0, ...]` | foot「0にしました」、dice「保持します」が1回ずつ |
| もう一度送る | `[1,2,3,4,5, 6,7,8,9,10, 0, ...]` | 「復活しました」が1回ずつ |
| foot に3個だけ送る | foot の場所は前の値のまま | 「長さが違うので捨てました (3個)」が1秒に1回 |

## 安全

- **起動した直後は、まだ何も届いていないので全スロット0が流れる。** `hold` の基板も0なので、
  **サーボは0度へ動く**。担当ノードが送り始めると、その値に変わる。
  サーボの基板は、担当ノードを先に起動するか、0度に動いても危なくない姿勢で起動する。
- **slot_mux 自体が落ちると、`serial_tx_[ID]` が止まる。** でも ros2can (`--nogui`) は最後の1枚を
  20Hz で送り直し続ける (ros2can の `tx_watchdog.py` の説明)。ファームから見ると通信は切れていないので、
  **足回りの MD は最後の値で回り続ける**。
  ros2can の `tx_watchdog_sec` を使えば全スロット0にできるが、1つの値で全デバイスにかかるので、サーボも0度へ動く。
  方向としては、ros2can に**デバイスごとの `tx_watchdog`** (MD のバスだけ0にする) を提案することにした (2026-11-25)。
  **まだ入っていない**。
- 実機で試すときは、非常停止をすぐ押せるようにしておく。

## 中身

| ファイル | 内容 |
|:---|:---|
| `include/slot_mux/frame_setup.hpp` | `slot_mux::FrameSetup`。区切り方を持ち、配列をつなげる部品。ROS に依存しない |
| `src/slot_mux_node.cpp` | `SlotMuxNode`。パラメータを読み、基板ごとのトピックを受け取り、タイムアウトを調べ、`FrameSetup` で1枚にして一定周期で送る |
| `config/slot_mux.yaml` | 桜凰の設定 |
| `launch/slot_mux.launch.py` | YAML を読み、LOCALHOST を付けて起動する |

`FrameSetup` の関数

| 関数 | 内容 |
|:---|:---|
| `FrameSetup(node_count, slots_per_node)` | 区切り方を決める。0以下や合計24超えは例外 |
| `totalSlots()` | 使うスロットの数 (`node_count × slots_per_node`) |
| `returnSlotIndex(node_index, local)` | グローバル index を計算する。範囲外は例外 |
| `isValidBoardData(data)` | 長さが `slots_per_node` ちょうどかを調べる |
| `assembleFrame(boards)` | 基板ごとの配列をつなげて24個にする。長さが違う基板 (空も含む) と、足りない基板の分は0のまま。例外は投げない |

`SlotMuxNode` の中の流れ

| いつ | 関数 | すること |
|:---|:---|:---|
| 起動したとき | コンストラクタ | パラメータを読んで調べる (おかしければ例外 → `main` で FATAL)。基板ごとの箱・最後に届いた時刻・タイムアウト中かのフラグを用意し、送信・タイマー・基板ごとの受信を作る |
| `<基板名>_tx` が届いたとき | `onBoardData` | 長さを調べる。正しければ箱に入れて時刻を記録し、タイムアウト中だったら「復活しました」。違えば WARN を出して捨てる |
| 周期ごと | `onTimer` | 基板ごとにタイムアウトを調べ (`zero` なら箱を空にする)、`assembleFrame` で1枚にして `serial_tx_[ID]` に送る |

基板ごとの受信は、ラムダで「何番目の基板か」を渡している。RRST の多くは `std::bind` で渡しているが、
`std::bind` に余分な引数を付けると rclcpp がコールバックの型を判断できず、ビルドできない
(ラムダのサブスクライバは `cubemars_ctrl` にもある)。

## これまでの段階

| 段階 | 内容 | 状態 |
|:---|:---|:---|
| 2-3 | パラメータとタイマーで一定周期に送る。基板ごとの `<基板名>_tx` を受け取ってつなげる | 完成 |
| 2-4 | 基板ごとのタイムアウト (`timeout_sec`、`timeout_modes`) | 完成 |
| 2-5 | RX を基板ごとに切って配る | やめた (各ノードが直接読む) |
| 2-6 | launch ファイル | 完成。実機での確認はまだ |

この方式の前は、スロット1つずつに名前を付けて扱う「名前付きチャンネル」方式で作っていた。
仕組みが大きくなりすぎるので単純連結に変えた (2026-11-30)。前のコードは、作者の手元のブランチ
`archive/named-channels` にある。

## ライセンス

Apache-2.0 (`LICENSE` 参照)
