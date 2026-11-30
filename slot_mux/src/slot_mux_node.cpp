#include<optional>
#include "rclcpp/rclcpp.hpp"
#include "slot_mux/frame_setup.hpp"


class SlotMuxNode : public rclcpp::Node
{
private:
    int device_id_;
    std::vector<std::string> boards_;
    std::optional<slot_mux::FrameSetup> frame_setup_;
public:
    SlotMuxNode() : Node("slot_mux_node")
    {
        device_id_ = declare_parameter<int> ("device_id", 101);
        const int slots_per_node = declare_parameter<int> ("slots_per_node" , 5);
        boards_ = declare_parameter<std::vector<std::string>> ("boards" , std::vector<std::string>{});

        frame_setup_.emplace(static_cast<int>(boards_.size()),slots_per_node);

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