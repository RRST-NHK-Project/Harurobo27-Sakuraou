/*
FrameSetup: ros2can の24スロットフレームを、CAN バス上の基板ごとに区切るための部品
Copyright (c) 2026 RRST-NHK-Project
ライセンス: Apache-2.0 (package.xml / LICENSE 参照)

[このファイルの役割]
ros2can (CANホスト) は serial_tx_[DEVICE_ID] で int16 x 24 の配列を1枚まるごと受け取り、
ホストマイコンが基板 (CAN ノード) ごとに slots_per_node 個ずつ切り分けて配っている。
slot_mux はその逆で、各基板の担当ノードから届いた slots_per_node 個の配列を、
node 順につなげて24個の1枚にする (単純連結)。
このファイルは、その「区切り方」を持ち、間違った設定を起動時に弾くための部品。
ROSには依存しない (rclcpp を include しない) ので、単体でテストできる。

[スロットの区切り方]
  区切り方を決めているのはファーム (config.hpp の CAN_NODE_COUNT / CAN_SLOTS_PER_NODE)。
  ここではそれと同じ値を使う。
  グローバル index = node_index * slots_per_node + local
  node_index は 0始まり。CAN_ID とは node_index = (CAN_ID % 100) - 1 の関係
  (例: CAN_ID 101 = node0 = 足回り基板)。

[例外 (std::invalid_argument) で弾くもの]
  - コンストラクタ: node_count / slots_per_node が 0以下、または合計が24を超える
  - returnSlotIndex(): node_index / local が範囲外
  設定ミスは「動いている最中」ではなく「起動した瞬間」に見つけたいので、例外で止める。

[使い方]
  FrameSetup bus(2, 5);              // 基板2枚 (foot, dice)、1基板あたり5スロット
  int idx = bus.returnSlotIndex(1, 0);   // dice (node1) の local 0 → グローバル index 5
*/
//以下定義
/*------------------------------------------------------------------------------------------------------------*/
#pragma once // ヘッダファイルの多重includeを防ぐためのお守り


#include <stdexcept>
#include <string>
#include <vector>
#include <cstdint>
#include <algorithm>


namespace slot_mux
{


class FrameSetup
{ // スロット番号を返すためのクラスの定義
private:
    int node_count_;
    int slots_per_node_;

public:


    bool isValidBoardData(const std::vector<int16_t> &data) const
    {
        return data.size() == static_cast<size_t>(slots_per_node_);
    }

    int totalSlots() const // 24スロットのうち、何スロットを使うかを返す関数
    {
        return node_count_ * slots_per_node_;
    }

    FrameSetup(int node_count, int slots_per_node) // node_count = 1, slots_per_node = 5 のように、コンストラクタでノード数とスロット数を指定する
        : node_count_(node_count), slots_per_node_(slots_per_node)
    {
        if (totalSlots() > 24 || node_count_ <= 0 || slots_per_node_ <= 0) // 25スロット以上、またはノード数・スロット数が0以下の場合は例外を投げる
        {
            throw std::invalid_argument("無効な1バスごとのノード数、または1ノードごとのスロット数です。ノード数*ノードごとのスロット数は1以上,24以下である必要があります");
        }
    }

    int returnSlotIndex(int node_index, int local_slot_id) const
    {
        if (node_index >= node_count_ || local_slot_id >= slots_per_node_ || node_index < 0 || local_slot_id < 0 )
        {
            throw std::invalid_argument("無効なスロット指定です。node_index=" + std::to_string(node_index) + ", local_slot_id=" + std::to_string(local_slot_id) +
                                        "は、node_count=" + std::to_string(node_count_) +
                                        ", slots_per_node=" + std::to_string(slots_per_node_) + "の範囲外です");
        }
        return (node_index * slots_per_node_) + local_slot_id; // グローバルindexを返す
    }


    std::vector<int16_t> assembleFrame(const std::vector<std::vector<int16_t>> &boards) const
    {
        std::vector<int16_t> frame(24,0);
        int count = std::min(node_count_ ,static_cast<int>(boards.size())); // boards が少ない(まだ届いていない)ときは配列の外を読まないように、
                                                                            //多いときは returnSlotIndex が例外を投げないように
        for(int i = 0; i < count; i++)
        {
            if(! isValidBoardData(boards[i]))
            {
                continue; // 長さが不正のとき
            }

            for(int local = 0; local < slots_per_node_; local++)
            {
                int index = returnSlotIndex(i,local);
                frame[index] = boards[i][local];
            }
        }

        return frame;
    }

};

} // namespace slot_mux
