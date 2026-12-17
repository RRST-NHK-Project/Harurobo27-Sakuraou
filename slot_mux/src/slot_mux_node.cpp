#include<optional>
#include<functional>
#include<chrono>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "slot_mux/frame_setup.hpp"


class SlotMuxNode : public rclcpp::Node
{
private:

    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr tx_pub_;


    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr> board_subs_; //data_

    int device_id_;
    std::vector<std::string> boards_;
    std::vector<std::vector<int16_t>> board_data_;
    std::optional<slot_mux::FrameSetup> frame_setup_;

    enum class TimeoutMode { kZero, kHold };
    std::vector <TimeoutMode> timeout_modes_;
    rclcpp::Duration timeout_{0, 0};

    std::vector<rclcpp::Time> last_rx_time_;
    std::vector<bool> timed_out_;


    void onTimer()
    {
        std_msgs::msg::Int16MultiArray msg;

        const rclcpp::Time current = now();
        for(size_t k = 0; k < boards_.size(); k++)
        {
            if (board_data_[k].empty()) continue;
            if (current - last_rx_time_[k] <= timeout_) continue;
            if (timed_out_[k]) continue;
            timed_out_[k] = true;
            if (timeout_modes_[k] == TimeoutMode::kZero)
            {
                board_data_[k].clear();
                RCLCPP_WARN(get_logger(), "%s_txが届かないので0にしました", boards_[k].c_str());
            }
            else
            {
                RCLCPP_WARN(get_logger(), "%s_txが届かないので前回の値を保持します", boards_[k].c_str());
            }
        }
        msg.data = frame_setup_-> assembleFrame(board_data_);
        tx_pub_-> publish(msg);

    }

    void onBoardData(const std_msgs::msg::Int16MultiArray::ConstSharedPtr msg, size_t board_index)
    {
        if(!frame_setup_-> isValidBoardData(msg->data))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s_tx の長さが違うので捨てました (%zu個)",
                boards_[board_index].c_str(), msg->data.size());
            return;
        }
        board_data_[board_index] = msg->data;
        last_rx_time_[board_index] = now();

        if (timed_out_[board_index])
        {
            RCLCPP_INFO(get_logger(), "%s_tx が復活しました", boards_[board_index].c_str());
            timed_out_[board_index] = false;
        }
    }

public:
    SlotMuxNode() : Node("slot_mux_node")
    {
        device_id_ = declare_parameter<int> ("device_id", 101);
        const int slots_per_node = declare_parameter<int> ("slots_per_node" , 5);
        boards_ = declare_parameter<std::vector<std::string>> ("boards" , std::vector<std::string>{});
        frame_setup_.emplace(static_cast<int>(boards_.size()),slots_per_node);
        board_data_.resize(boards_.size());

        last_rx_time_.assign(boards_.size(), now());
        timed_out_.assign(boards_.size(), false);

        const double publish_rate_hz = declare_parameter<double>("publish_rate_hz" ,50.0);
        if (publish_rate_hz <= 0) throw std::invalid_argument("publish_rateは0より大きくしてください");


        const double timeout_sec = declare_parameter<double>("timeout_sec", 0.5);
        if (timeout_sec <= 0.0) throw std::invalid_argument("timeout_secは0より大きくしてください");
        timeout_ = rclcpp::Duration::from_seconds(timeout_sec);

        const auto modes = declare_parameter<std::vector<std::string>>("timeout_modes", std::vector<std::string>{});
        if (modes.size() != boards_.size())
        {
            throw std::invalid_argument("timeout_modesの数(" + std::to_string(modes.size()) + ")がboardsの数("
            + std::to_string(boards_.size()) + ")と一致しません");
        }

        for(const auto &mode : modes)
        {
            if(mode == "zero") timeout_modes_.push_back(TimeoutMode::kZero);
            else if(mode == "hold") timeout_modes_.push_back(TimeoutMode::kHold);
            else throw std::invalid_argument("timeout_modesの要素はzeroかholdである必要があります。無効な値:" + mode);
        }



        tx_pub_ = create_publisher<std_msgs::msg::Int16MultiArray>("serial_tx_" + std::to_string(device_id_), 10);
        timer_ = create_wall_timer(
                std::chrono::duration<double>(1.0 / publish_rate_hz),
                std::bind(&SlotMuxNode::onTimer,this));

        for(size_t i = 0; i < boards_.size(); i++)
        {
            board_subs_.push_back(create_subscription<std_msgs::msg::Int16MultiArray>(
                boards_[i] +  "_tx", 10,
                [this,i](const std_msgs::msg::Int16MultiArray::ConstSharedPtr msg)
                { onBoardData(msg, i) ;}));

        }

        RCLCPP_INFO(get_logger(), "slot_mux Activate | device_id:%d,基板%zu枚, %dスロット使用",device_id_ ,boards_.size(), frame_setup_-> totalSlots() );
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc,argv);

    std::shared_ptr<SlotMuxNode> node;
    try
    {
        node = std::make_shared<SlotMuxNode> ();
    }
    catch(const std::exception &e)
    {
        RCLCPP_FATAL(rclcpp::get_logger("slot_mux_node"),"起動に失敗しました: %s", e.what());
        rclcpp::shutdown();
        return 1; // fail 1
    }

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}