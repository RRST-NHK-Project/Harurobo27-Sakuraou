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



    void onTimer()
    {
        std_msgs::msg::Int16MultiArray msg;
        msg.data = frame_setup_-> assembleFrame(board_data_);
        tx_pub_-> publish(msg);

    }

    void onBoardData(const std_msgs::msg::Int16MultiArray::ConstSharedPtr msg, size_t board_index)
    {
        if(!frame_setup_-> isValidBoardData(msg->data))
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s/tx の長さが違うので捨てました (%zu個)",
                boards_[board_index].c_str(), msg->data.size());
            return;
        }
        board_data_[board_index] = msg->data;
    }

public:
    SlotMuxNode() : Node("slot_mux_node")
    {
        device_id_ = declare_parameter<int> ("device_id", 101);
        const int slots_per_node = declare_parameter<int> ("slots_per_node" , 5);
        boards_ = declare_parameter<std::vector<std::string>> ("boards" , std::vector<std::string>{});
        frame_setup_.emplace(static_cast<int>(boards_.size()),slots_per_node);
        board_data_.resize(boards_.size());

        const double publish_rate_hz = declare_parameter<double>("publish_rate_hz" ,50.0);
        if (publish_rate_hz <= 0) throw std::invalid_argument("publish_rateは0より大きくしてください");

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