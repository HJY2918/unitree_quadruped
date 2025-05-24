//
// Created by biao on 24-9-11.
//

#include <keyboard_input/KeyboardInput.h>

// 构造函数：初始化节点、发布者、定时器和键盘输入设置
KeyboardInput::KeyboardInput() : Node("keyboard_input_node") {
    // 创建一个发布者，发布控制输入消息到 "control_input" 主题，队列大小为 10
    publisher_ = create_publisher<control_input_msgs::msg::Inputs>("control_input", 10);
    
    // 创建一个定时器，每100微秒调用一次 `timer_callback` 函数
    timer_ = create_wall_timer(std::chrono::microseconds(100), std::bind(&KeyboardInput::timer_callback, this)); 
    inputs_ = control_input_msgs::msg::Inputs();  // 初始化控制输入消息

    // 保存当前终端的输入输出设置（用于恢复原始状态）
    tcgetattr(STDIN_FILENO, &old_tio_);
    new_tio_ = old_tio_;  // 复制当前设置
    new_tio_.c_lflag &= (~ICANON & ~ECHO);  // 禁用缓冲输入模式和回显
    tcsetattr(STDIN_FILENO, TCSANOW, &new_tio_);  // 应用新的终端设置
    RCLCPP_INFO(get_logger(), "节点已初始化，请输入键值，按 Ctrl+C 退出。");
}

// 定时器回调函数，每100微秒调用一次
void KeyboardInput::timer_callback() {
    // 如果有键盘输入
    if (kbhit()) {
        char key = getchar();  // 获取键值
        check_command(key);  // 检查键值是否是命令
        if (inputs_.command == 0) check_value(key);  // 如果没有命令，则检查是否为方向键输入
        else {  // 如果是命令，则重置所有方向输入
            inputs_.lx = 0;
            inputs_.ly = 0;
            inputs_.rx = 0;
            inputs_.ry = 0;
            inputs_.roll = 0;
            inputs_.pitch = 0;
            reset_count_ = 100;  // 重置计数器
        }
        // 发布当前的控制输入消息
        publisher_->publish(inputs_);
        just_published_ = true;  // 标记刚刚发布过消息
    } else {
        // 如果刚刚发布过消息，则在100次定时器调用后重置命令
        if (just_published_) {
            reset_count_ -= 1;
            if (reset_count_ == 0) {
                just_published_ = false;
                if (inputs_.command != 0) {
                    inputs_.command = 0;
                    publisher_->publish(inputs_);  // 发布命令重置的消息
                }
            }
        }
    }
}

// 检查键值是否对应某个命令
void KeyboardInput::check_command(const char key) {
    switch (key) {
        case '1':
            inputs_.command = 1; // L2_B
            break;
        case '2':
            inputs_.command = 2; // L2_A
            break;
        case '3':
            inputs_.command = 3; // L2_X
            break;
        case '4':
            inputs_.command = 4; // L2_Y
            break;
        case '5':
            inputs_.command = 5; // L1_A
            break;
        case '6':
            inputs_.command = 6; // L1_B
            break;
        case '7':
            inputs_.command = 7; // L1_X
            break;
        case '8':
            inputs_.command = 8; // L1_Y
            break;
        case '9':
            inputs_.command = 9;  // 自定义命令
            break;
        case '0':
            inputs_.command = 10;  // 自定义命令
            break;
        case ' ':  // 空格重置所有输入
            inputs_.lx = 0;
            inputs_.ly = 0;
            inputs_.rx = 0;
            inputs_.ry = 0;
            inputs_.roll = 0;
            inputs_.pitch = 0;
            inputs_.command = 0;
            break;
        default:
            inputs_.command = 0;  // 未知输入时，重置命令
            break;
    }
}

// 检查键值是否对应方向控制
void KeyboardInput::check_value(char key) {
    switch (key) {
        // 控制左侧方向
        case 'w': case 'W':
            inputs_.ly = min<float>(inputs_.ly + sensitivity_left_, 1.0);  // 增加y轴正方向输入
            break;
        case 's': case 'S':
            inputs_.ly = max<float>(inputs_.ly - sensitivity_left_, -1.0);  // 增加y轴负方向输入
            break;
        case 'd': case 'D':
            inputs_.lx = min<float>(inputs_.lx + sensitivity_left_, 1.0);  // 增加x轴正方向输入
            break;
        case 'a': case 'A':
            inputs_.lx = max<float>(inputs_.lx - sensitivity_left_, -1.0);  // 增加x轴负方向输入
            break;

        // 控制右侧方向
        case 'i': case 'I':
            inputs_.ry = min<float>(inputs_.ry + sensitivity_right_, 1.0);  // 增加右侧y轴正方向输入
            break;
        case 'k': case 'K':
            inputs_.ry = max<float>(inputs_.ry - sensitivity_right_, -1.0);  // 增加右侧y轴负方向输入
            break;
        case 'l': case 'L':
            inputs_.rx = min<float>(inputs_.rx + sensitivity_right_, 1.0);  // 增加右侧x轴正方向输入
            break;
        case 'j': case 'J':
            inputs_.rx = max<float>(inputs_.rx - sensitivity_right_, -1.0);  // 增加右侧x轴负方向输入
            break;

        // 控制俯仰和滚转
        case 't': case 'T':
            inputs_.roll = min<float>(inputs_.roll + sensitivity_roll_, 1.0);
            break;
        case 'g': case 'G':
            inputs_.roll = max<float>(inputs_.roll - sensitivity_roll_, -1.0);
            break;
        case 'f': case 'F':
            inputs_.pitch = min<float>(inputs_.pitch + sensitivity_pitch_, 1.0);
            break;
        case 'h': case 'H':
            inputs_.pitch = max<float>(inputs_.pitch - sensitivity_pitch_, -1.0);
            break;
        default:
            break;
    }
}

// 检测是否有键盘输入
bool KeyboardInput::kbhit() {
    timeval tv = {0L, 0L};  // 定义一个0秒的超时时间
    fd_set fds;  // 定义文件描述符集合
    FD_ZERO(&fds);  // 清空集合
    FD_SET(STDIN_FILENO, &fds);  // 将标准输入加入集合
    return select(STDIN_FILENO + 1, &fds, NULL, NULL, &tv);  // 检查标准输入是否有数据
}

// 主函数，初始化ROS2节点并启动控制器
int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);  // 初始化ROS2
    auto node = std::make_shared<KeyboardInput>();  // 创建节点对象
    spin(node);  // 启动节点
    rclcpp::shutdown();  // ROS2关闭
    return 0;
}
