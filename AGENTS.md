# AGENTS.md

AIコーディングエージェント向けの作業ガイド。人間向けの説明は各パッケージの README.md を参照。
ここに書いてあるのは**決まっていること**だけ。まだ決まっていないこと(「予定」と書いたもの)は、
勝手に決めずにユーザーに確認する。

## プロジェクト概要

関西春ロボコン2027 に出る、立命館の機体「桜凰」の ROS 2 パッケージ群。
ROS 2 Jazzy / Ubuntu 24.04 が前提。

このリポジトリは、RRST 共通のワークスペース `rrst-ros2-ws-Harurobo27-Sakuraou/` の中に入っている
**別のリポジトリ**(入れ子)。Git の操作は、このディレクトリの中で行う
(外側で `git add` すると「embedded git repository」の警告が出る)。

| パス | 内容 | 状態 |
|:---|:---|:---|
| `slot_mux/` | 基板ごとの指令トピックを node の順につなげて、ros2can の `serial_tx_[ID]` (24スロット) にして送る | 完成 (受け取り・基板ごとのタイムアウト・launch)。実機での確認はまだ |
| `omuni_teleop/` | 4輪オムニの走行ノード (`take_omuni`) | 書きかけ。slot_mux に合わせた作りにはまだなっていない |
| `central_control/` | モード切替・非常停止・入力選択 (判断の担当) | 予定。中身はまだない |

外側のワークスペースにある RRST 共通パッケージ(`ros2can`、`common`、`esc_ctrl`、`damiao_ctrl`、
`robstride_ctrl` など)は**このリポジトリの持ち物ではない**。桜凰の都合で変更しない。

### 信号の流れ (予定を含む)

```
PS4 ×2 → joy_node ×2 → central_control → omuni_teleop ──→ Sakuraou_foot_tx (5個) ─┐
                                        → 機構ノード   ──→ Sakuraou_dice_tx (5個) ─┤
                                                                                    ↓
                                                                                slot_mux
                                                                                    ↓ serial_tx_101 (24個)
ros2can (PC) ⇔ USB ⇔ 足回り基板 (CANホスト, node0) ⇔ CAN ⇔ dice 基板 (node1)
    ↓ serial_rx_101_unwrapped (24個) → omuni_teleop / 機構ノードが直接読む
```

## コマンド

```bash
# ビルドと起動 (外側のワークスペースのルートで)
cd ~/Robocon_RRST/rrst-ros2-ws-Harurobo27-Sakuraou
colcon build --packages-select slot_mux
source install/setup.bash
ros2 launch slot_mux slot_mux.launch.py

# 確認 (別のターミナルで。launch が LOCALHOST を付けるので、こちらも付けないと見えない)
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /serial_tx_101
ros2 topic hz /serial_tx_101
ros2 topic pub -r 10 /Sakuraou_foot_tx std_msgs/msg/Int16MultiArray "{data: [1,2,3,4,5]}"
```

- **git は内側、colcon は外側。** 内側のリポジトリの中で `colcon build` すると、内側に `build/` `install/` `log/`
  ができて、外側の `install/` と混ざる(`.gitignore` に入っているので git には入らない)。
- launch を使わずに `ros2 run` で起動するときは `--params-file install/slot_mux/share/slot_mux/config/slot_mux.yaml`
  を付ける。付けないと `boards` が空になり、`[FATAL]` で止まる。これは正しい動き。
- 機体なしで確かめる手順と、期待される出力は `slot_mux/README.md`「機体なしで動きを確かめる」にある。

このリポジトリには CI (`.github/`) もテストのコードも無い。外側のワークスペースの CI はこのリポジトリを
含まないので、push してもビルドは自動で確かめられない。変更したら手元でビルドと起動を確かめる。

## 重要な設計上の前提 (壊しやすいポイント)

- **ros2_control は使わない。** 必要なものだけを軽く自作する方針。既存の RRST パッケージや
  ROS 標準パッケージで済むものは、自作する前に必ずそれを探す。
- **slot_mux は単純連結。** 各基板の担当ノードが `slots_per_node` 個の配列を送り、slot_mux はそれを
  node の順につなげるだけ。スロット1つずつに名前を付ける方式(名前付きチャンネル)は 2026-11-30 にやめた。
  その方向の仕組み(チャンネル登録、名前から index を引く、など)を足さない。
- **上書き合戦のうち、slot_mux が解決するのは「基板どうし」だけ。** ros2can は `serial_tx_[ID]` に
  最後に届いた1枚をそのまま使うので、複数のノードが24個まるごと送ると上書きし合う。
  slot_mux は基板ごとのトピックを受けて1枚にまとめるので、足回りと機構が別々に送ってもぶつからない。
  ただし、次の2つは slot_mux の外で起きるので防げない。**ルールとして守る**。
  - **`serial_tx_[ID]` を publish するのは slot_mux だけ。** slot_mux を通らずに直接送るものがいると、
    slot_mux の1枚が上書きされる。`esc_ctrl` などの既存パッケージや、ros2can の GUI を相乗りクライアント
    として開いた場合も publish するので、同じデバイスで併用しない。
  - **1枚の基板を担当するノードは1つだけ。** slot_mux が持つ箱は基板ごとに1つなので、同じ基板の
    トピックに2つのノードが送ると、最後に届いたほうで上書きされる。
- **slot_mux は TX (PC → マイコン) だけを扱う。** RX は分けない。各ノードは ros2can の
  `serial_rx_[ID]_unwrapped` を直接読む(ESP32 の PCNT は ±32767 で 0 に戻るので、折り返し処理を自作しない)。
- **スロットの区切り方を決めているのはファーム。** 1フレームは int16 × 24 で固定。
  `index = node_index * slots_per_node + local`、`node_index = (CAN_ID % 100) - 1`。
  1本のバスの全基板は同じスロット数でないといけない(ファームの `CAN_SLOTS_PER_NODE` は1つの値)。
  slot_mux の `boards` の数と `slots_per_node` は、ファームの `CAN_NODE_COUNT` / `CAN_SLOTS_PER_NODE` に
  合わせる。ずれてもエラーにならず、値が別の基板に届く。
- **`FrameSetup` (`slot_mux/include/slot_mux/frame_setup.hpp`) は ROS に依存させない。**
  rclcpp を include しない。ROS なしで単体テストできるようにするため。
- **設定ミスは起動時に例外 (`std::invalid_argument`) で止める。動作中は例外を投げない。**
  ノードのコンストラクタで投げた例外は `main` で受けて `RCLCPP_FATAL` を出して終わる。
  制御周期の中(`assembleFrame` など)では、長さが違う配列は `continue` で飛ばして0のままにする。
  試合中にノードが落ちるのを避けるため。
  - `rclcpp::Time` の引き算は、時計の種類が違うと例外を投げる。`last_rx_time_` を `resize` ではなく
    `assign(数, now())` で埋めているのはこのため。空の `rclcpp::Time` を作って比べない。
- **基板ごとのタイムアウトは、箱を空にすることで0にしている。** `zero` は `board_data_[k].clear()` するだけで、
  `assembleFrame` が空(長さ違い)の箱を飛ばして0にする。`timed_out_` は WARN / INFO を1回だけ出すためのフラグ。
  `hold` は箱を空にしないので、このフラグが無いと周期ごとに WARN が出続ける(実際に 3.5秒で175回出た)。
- **YAML のパラメータ名を間違えても、ROS は黙って無視して既定値で動く。** 名前を変えるときは、
  コードの `declare_parameter` と YAML と README のパラメータ表を必ず一緒に直す。
- 各 local 番号の意味(どれがモーターで、どれがサーボか)は、基板のファーム(`BOARD_VARIANT`)で決まる。
  既存のバリアント(SOKI/MES/SS)ではモータードライバが最大2つなので、足回り基板(MD 4つ + エンコーダ 4つ)
  には新しいバリアントが要る。dice 基板(サーボ + エアシリンダ)のバリアントは未定(`BOARD_SS` は
  1ノード9スロットなので、5スロットのバスに乗せられない)。どちらも ros2can 側の変更になるので、
  ros2can の AGENTS.md「新しい基板を追加する」に従い、先にユーザーに確認する。

## 安全

このコードは実機のモーター・サーボ・電磁弁を動かす。スロットの割り当て、値の範囲(クランプ)、
起動時やタイムアウト時の出力に関わる変更は、意図しない動作につながりうることをユーザーに明示する。

- **slot_mux は、起動した直後は全スロット0を送る。** まだ何も届いていない基板は、`hold` でも0になる
  (「最後の値」がまだ無いため)。モーターは止まるが、**サーボは0度へ動く**。
- 担当ノードが落ちたときは、slot_mux の基板ごとのタイムアウトで止める。止め方は `timeout_modes` で、
  MD 基板は `zero`、サーボ・電磁弁の基板は `hold`。ros2can の `tx_watchdog_sec` (既定は無効) は
  `serial_tx_[ID]` が途切れると**全スロットを0にする**(サーボも0度へ動く)ので、こちらは使っていない。
- **slot_mux 自体が落ちたときの止め方は、まだ入っていない。** ros2can (`--nogui`) は最後の1枚を 20Hz で
  送り直し続ける(`ros2can/ros2can/tx_watchdog.py`)ので、ファームから見ると通信が切れず、足回りの MD は最後の値で
  回り続ける。`tx_watchdog_sec` は全デバイスに1つの値なので、使うとサーボも0度へ動く。
  方向は「ros2can にデバイスごとの `tx_watchdog` を提案する」(2026-11-25 にユーザーが選んだ)。
  ros2can は RRST 共通なので、ここから勝手に変えない。進み具合はユーザーに確認する。
- 実機を動かすときは、ほかの PC の `/joy` が混ざらないように `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
  を付ける(RRST で実際に混ざった例がある。`robstride_ctrl/launch/robstride_ctrl.launch.py` 参照)。

## コーディング規約

- コメント・ドキュメントは**日本語**。何をしているかより「なぜそうしたか」を書く。
- 名前の付け方:

  | 種類 | 書き方 | 例 |
  |:---|:---|:---|
  | 型 (class / struct / enum class) | PascalCase | `FrameSetup`、`SlotMuxNode` |
  | 関数 | camelCase | `assembleFrame`、`totalSlots`、`onTimer` |
  | 変数・引数 | snake_case | `slots_per_node`、`publish_rate_hz` |
  | メンバ変数 | snake_case + 末尾 `_` | `board_data_`、`tx_pub_` |
  | enum の値・定数 | `k` + PascalCase | `kZero` |

  enum の `k` 始まりは `robstride_ctrl` / `damiao_ctrl` の `slot_layout.hpp` にならった。
  RRST の既存パッケージ(`esc_ctrl` など)は関数が snake_case だが、このリポジトリでは camelCase に統一する。
- ROS ノードの書き方は RRST の既存パッケージ(`esc_ctrl`、`robstride_ctrl`)に合わせる。
  - タイマーのコールバックは `std::bind(&クラス::関数, this)` で渡す。
  - サブスクライバも、引数が `msg` だけなら `std::bind(&クラス::関数, this, std::placeholders::_1)`。
    **「何番目の基板か」のような引数を足すときはラムダにする**
    (`[this, i](const 型::ConstSharedPtr msg) { onBoardData(msg, i); }`)。`std::bind` に余分な引数を付けると、
    rclcpp がコールバックの型を判断できずにビルドできない。ラムダのサブスクライバは `cubemars_ctrl` にもある。
    `std::function` で包む方法もあるが、RRST では使われていないので使わない。
  - サブスクライバのメッセージは `ConstSharedPtr` で受ける(中身を書き換えないため)。
  - トピック名は先頭に `/` を付けない(`"serial_tx_" + std::to_string(id)`)。キューの深さは `10`。
  - 周期は `std::chrono::duration<double>(秒)` で渡す。
  - パブリッシャやタイマーは `rclcpp::Publisher<...>::SharedPtr` / `rclcpp::TimerBase::SharedPtr` の
    メンバ変数にしまう(しまわないとすぐ捨てられて動かない)。
- ヘッダは `#pragma once`。中身は**パッケージ名と同じ namespace** で囲み、閉じかっこに
  `}  // namespace <名前>` を付ける。`#include` は namespace の外に置く。
- ヘッダの中で `using namespace` を書かない。
- ヘッダに書く namespace 直下の関数には `inline` を付ける(複数のファイルから include すると、
  付けないとリンクで「同じ関数が2つ」のエラーになる)。
- パッケージ名に大文字は使わない。
- コミットメッセージは日本語の短い1行。
