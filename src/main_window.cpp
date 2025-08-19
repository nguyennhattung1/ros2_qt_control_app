#include "ros2_qt_control_app/main_window.hpp"
#include "ros2_qt_control_app/map_widget.hpp"
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QPushButton>
#include <QSlider>
#include <QLabel>
#include <QGroupBox>
#include <QKeyEvent>
#include <QStyle>

MainWindow::MainWindow(std::shared_ptr<rclcpp::Node> node, QWidget *parent)
    : QMainWindow(parent)
    , ros_node_(node)
    , linear_velocity_(0.0)
    , angular_velocity_(0.0)
    , max_linear_speed_(1.0)
    , max_angular_speed_(1.0)
    , forward_pressed_(false)
    , backward_pressed_(false)
    , left_pressed_(false)
    , right_pressed_(false)
    , is_controlling_(false)
{
    setupUI();
    connectSignals();
    
    // Setup ROS2 publishers and subscribers
    cmd_vel_pub_ = ros_node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    
    map_sub_ = ros_node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10,
        std::bind(&MainWindow::mapCallback, this, std::placeholders::_1));
    
    // Setup timer for ROS2 spinning
    ros_timer_ = new QTimer(this);
    connect(ros_timer_, &QTimer::timeout, this, &MainWindow::updateROS);
    ros_timer_->start(50); // 20 Hz
    
    // Setup timer for continuous velocity publishing
    publish_timer_ = new QTimer(this);
    connect(publish_timer_, &QTimer::timeout, this, &MainWindow::publishContinuous);
    publish_timer_->start(20); // 10 Hz - publish velocity continuously
    
    RCLCPP_INFO(ros_node_->get_logger(), "Qt Control Application started");
}

MainWindow::~MainWindow()
{
    // Send stop command before closing
    linear_velocity_ = 0.0;
    angular_velocity_ = 0.0;
    publishVelocity();
}

void MainWindow::setupUI()
{
    // Central widget
    QWidget *central_widget = new QWidget(this);
    setCentralWidget(central_widget);
    
    // Main layout
    QHBoxLayout *main_layout = new QHBoxLayout(central_widget);
    
    // Left side - Map display
    map_widget_ = new MapWidget(this);
    map_widget_->setMinimumSize(600, 600);
    
    // Right side - Control panel
    QWidget *control_panel = new QWidget(this);
    QVBoxLayout *control_layout = new QVBoxLayout(control_panel);
    
    // Manual control group
    QGroupBox *manual_group = new QGroupBox("Manual Control", this);
    QGridLayout *manual_layout = new QGridLayout(manual_group);
    
    // Create control buttons with arrow symbols
    forward_btn_ = new QPushButton("↑\nForward (W)", this);
    backward_btn_ = new QPushButton("↓\nBackward (S)", this);
    left_btn_ = new QPushButton("←\nLeft (A)", this);
    right_btn_ = new QPushButton("→\nRight (D)", this);
    stop_btn_ = new QPushButton("⬜\nSTOP (Space)", this);
    
    // Set button sizes
    QSize btn_size(100, 70);
    forward_btn_->setMinimumSize(btn_size);
    backward_btn_->setMinimumSize(btn_size);
    left_btn_->setMinimumSize(btn_size);
    right_btn_->setMinimumSize(btn_size);
    stop_btn_->setMinimumSize(btn_size);
    
    // Style the stop button
    stop_btn_->setStyleSheet("QPushButton { background-color: #ff4444; color: white; font-weight: bold; }");
    
    // Arrange buttons in grid
    manual_layout->addWidget(forward_btn_, 0, 1);
    manual_layout->addWidget(left_btn_, 1, 0);
    manual_layout->addWidget(stop_btn_, 1, 1);
    manual_layout->addWidget(right_btn_, 1, 2);
    manual_layout->addWidget(backward_btn_, 2, 1);
    
    // Speed control group
    QGroupBox *speed_group = new QGroupBox("Speed Control", this);
    QVBoxLayout *speed_layout = new QVBoxLayout(speed_group);
    
    // Linear speed
    QHBoxLayout *linear_speed_layout = new QHBoxLayout();
    QLabel *linear_label = new QLabel("Linear Speed:", this);
    speed_slider_ = new QSlider(Qt::Horizontal, this);
    speed_slider_->setRange(0, 100);
    speed_slider_->setValue(30);  // Default to 30% speed
    speed_label_ = new QLabel("0.30 m/s", this);
    linear_speed_layout->addWidget(linear_label);
    linear_speed_layout->addWidget(speed_slider_);
    linear_speed_layout->addWidget(speed_label_);
    
    // Angular speed
    QHBoxLayout *angular_speed_layout = new QHBoxLayout();
    QLabel *angular_label = new QLabel("Angular Speed:", this);
    angular_speed_slider_ = new QSlider(Qt::Horizontal, this);
    angular_speed_slider_->setRange(0, 100);
    angular_speed_slider_->setValue(30);  // Default to 30% speed
    angular_speed_label_ = new QLabel("0.30 rad/s", this);
    angular_speed_layout->addWidget(angular_label);
    angular_speed_layout->addWidget(angular_speed_slider_);
    angular_speed_layout->addWidget(angular_speed_label_);
    
    speed_layout->addLayout(linear_speed_layout);
    speed_layout->addLayout(angular_speed_layout);
    
    // Status group
    QGroupBox *status_group = new QGroupBox("Status", this);
    QVBoxLayout *status_layout = new QVBoxLayout(status_group);
    status_label_ = new QLabel("Ready - Use buttons or keyboard to control", this);
    status_label_->setWordWrap(true);
    status_layout->addWidget(status_label_);
    
    // Debug info
    QLabel *debug_label = new QLabel("Publishing to: /cmd_vel", this);
    status_layout->addWidget(debug_label);
    
    // Keyboard shortcuts info
    QGroupBox *shortcuts_group = new QGroupBox("Keyboard Shortcuts", this);
    QVBoxLayout *shortcuts_layout = new QVBoxLayout(shortcuts_group);
    QLabel *shortcuts_label = new QLabel(
        "W/↑ - Forward\n"
        "S/↓ - Backward\n"
        "A/← - Turn Left\n"
        "D/→ - Turn Right\n"
        "Space - Stop", this);
    shortcuts_layout->addWidget(shortcuts_label);
    
    // Add all groups to control panel
    control_layout->addWidget(manual_group);
    control_layout->addWidget(speed_group);
    control_layout->addWidget(status_group);
    control_layout->addWidget(shortcuts_group);
    control_layout->addStretch();
    
    // Add to main layout
    main_layout->addWidget(map_widget_, 2);
    main_layout->addWidget(control_panel, 1);
    
    // Window settings
    setWindowTitle("ROS2 Qt Control Application");
    resize(1200, 700);
    
    // Set focus to receive keyboard events
    setFocusPolicy(Qt::StrongFocus);
}

void MainWindow::connectSignals()
{
    // Button press/release connections for continuous movement
    connect(forward_btn_, &QPushButton::pressed, this, &MainWindow::onForwardPressed);
    connect(forward_btn_, &QPushButton::released, this, &MainWindow::onForwardReleased);
    
    connect(backward_btn_, &QPushButton::pressed, this, &MainWindow::onBackwardPressed);
    connect(backward_btn_, &QPushButton::released, this, &MainWindow::onBackwardReleased);
    
    connect(left_btn_, &QPushButton::pressed, this, &MainWindow::onLeftPressed);
    connect(left_btn_, &QPushButton::released, this, &MainWindow::onLeftReleased);
    
    connect(right_btn_, &QPushButton::pressed, this, &MainWindow::onRightPressed);
    connect(right_btn_, &QPushButton::released, this, &MainWindow::onRightReleased);
    
    connect(stop_btn_, &QPushButton::clicked, this, &MainWindow::onStopPressed);
    
    // Speed slider connections
    connect(speed_slider_, &QSlider::valueChanged, this, &MainWindow::onSpeedChanged);
    connect(angular_speed_slider_, &QSlider::valueChanged, this, &MainWindow::onAngularSpeedChanged);
}

void MainWindow::keyPressEvent(QKeyEvent *event)
{
    if(event->isAutoRepeat()) return;
    
    switch(event->key()) {
        case Qt::Key_W:
        case Qt::Key_Up:
            onForwardPressed();
            break;
        case Qt::Key_S:
        case Qt::Key_Down:
            onBackwardPressed();
            break;
        case Qt::Key_A:
        case Qt::Key_Left:
            onLeftPressed();
            break;
        case Qt::Key_D:
        case Qt::Key_Right:
            onRightPressed();
            break;
        case Qt::Key_Space:
            onStopPressed();
            break;
    }
}

void MainWindow::keyReleaseEvent(QKeyEvent *event)
{
    if(event->isAutoRepeat()) return;
    
    switch(event->key()) {
        case Qt::Key_W:
        case Qt::Key_Up:
            onForwardReleased();
            break;
        case Qt::Key_S:
        case Qt::Key_Down:
            onBackwardReleased();
            break;
        case Qt::Key_A:
        case Qt::Key_Left:
            onLeftReleased();
            break;
        case Qt::Key_D:
        case Qt::Key_Right:
            onRightReleased();
            break;
    }
}

void MainWindow::onForwardPressed()
{
    forward_pressed_ = true;
    is_controlling_ = true;
    linear_velocity_ = max_linear_speed_ * (speed_slider_->value() / 100.0);
    status_label_->setText(QString("Moving Forward - Linear: %1 m/s").arg(linear_velocity_, 0, 'f', 2));
    RCLCPP_INFO(ros_node_->get_logger(), "Forward pressed: %f m/s", linear_velocity_);
}

void MainWindow::onForwardReleased()
{
    forward_pressed_ = false;
    if (!backward_pressed_) {
        linear_velocity_ = 0.0;
    }
    updateControllingState();
    status_label_->setText("Stopped");
    RCLCPP_INFO(ros_node_->get_logger(), "Forward released");
}

void MainWindow::onBackwardPressed()
{
    backward_pressed_ = true;
    is_controlling_ = true;
    linear_velocity_ = -max_linear_speed_ * (speed_slider_->value() / 100.0);
    status_label_->setText(QString("Moving Backward - Linear: %1 m/s").arg(linear_velocity_, 0, 'f', 2));
    RCLCPP_INFO(ros_node_->get_logger(), "Backward pressed: %f m/s", linear_velocity_);
}

void MainWindow::onBackwardReleased()
{
    backward_pressed_ = false;
    if (!forward_pressed_) {
        linear_velocity_ = 0.0;
    }
    updateControllingState();
    status_label_->setText("Stopped");
    RCLCPP_INFO(ros_node_->get_logger(), "Backward released");
}

void MainWindow::onLeftPressed()
{
    left_pressed_ = true;
    is_controlling_ = true;
    angular_velocity_ = max_angular_speed_ * (angular_speed_slider_->value() / 100.0);
    status_label_->setText(QString("Turning Left - Angular: %1 rad/s").arg(angular_velocity_, 0, 'f', 2));
    RCLCPP_INFO(ros_node_->get_logger(), "Left pressed: %f rad/s", angular_velocity_);
}

void MainWindow::onLeftReleased()
{
    left_pressed_ = false;
    if (!right_pressed_) {
        angular_velocity_ = 0.0;
    }
    updateControllingState();
    if (!forward_pressed_ && !backward_pressed_) {
        status_label_->setText("Stopped");
    }
    RCLCPP_INFO(ros_node_->get_logger(), "Left released");
}

void MainWindow::onRightPressed()
{
    right_pressed_ = true;
    is_controlling_ = true;
    angular_velocity_ = -max_angular_speed_ * (angular_speed_slider_->value() / 100.0);
    status_label_->setText(QString("Turning Right - Angular: %1 rad/s").arg(angular_velocity_, 0, 'f', 2));
    RCLCPP_INFO(ros_node_->get_logger(), "Right pressed: %f rad/s", angular_velocity_);
}

void MainWindow::onRightReleased()
{
    right_pressed_ = false;
    if (!left_pressed_) {
        angular_velocity_ = 0.0;
    }
    updateControllingState();
    if (!forward_pressed_ && !backward_pressed_) {
        status_label_->setText("Stopped");
    }
    RCLCPP_INFO(ros_node_->get_logger(), "Right released");
}

void MainWindow::onStopPressed()
{
    forward_pressed_ = false;
    backward_pressed_ = false;
    left_pressed_ = false;
    right_pressed_ = false;
    linear_velocity_ = 0.0;
    angular_velocity_ = 0.0;
    is_controlling_ = true; // Force publish stop command
    publishVelocity();
    is_controlling_ = false; // Then stop controlling
    status_label_->setText("EMERGENCY STOP - All velocities set to 0");
    RCLCPP_WARN(ros_node_->get_logger(), "Emergency stop activated!");
}

void MainWindow::onSpeedChanged(int value)
{
    speed_label_->setText(QString("%1 m/s").arg(value / 100.0, 0, 'f', 2));
    if (forward_pressed_) {
        linear_velocity_ = max_linear_speed_ * (value / 100.0);
    } else if (backward_pressed_) {
        linear_velocity_ = -max_linear_speed_ * (value / 100.0);
    }
}

void MainWindow::onAngularSpeedChanged(int value)
{
    angular_speed_label_->setText(QString("%1 rad/s").arg(value / 100.0, 0, 'f', 2));
    if (left_pressed_) {
        angular_velocity_ = max_angular_speed_ * (value / 100.0);
    } else if (right_pressed_) {
        angular_velocity_ = -max_angular_speed_ * (value / 100.0);
    }
}

void MainWindow::publishVelocity()
{
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear_velocity_;
    msg.linear.y = 0.0;
    msg.linear.z = 0.0;
    msg.angular.x = 0.0;
    msg.angular.y = 0.0;
    msg.angular.z = angular_velocity_;
    
    cmd_vel_pub_->publish(msg);
    
    // Debug output
    if (linear_velocity_ != 0.0 || angular_velocity_ != 0.0) {
        RCLCPP_DEBUG(ros_node_->get_logger(), 
                     "Publishing cmd_vel - Linear: %f, Angular: %f", 
                     linear_velocity_, angular_velocity_);
    }
}

void MainWindow::publishContinuous()
{
    // Only publish when actively controlling the robot
    if (is_controlling_) {
        publishVelocity();
    }
}

void MainWindow::updateControllingState()
{
    is_controlling_ = forward_pressed_ || backward_pressed_ || left_pressed_ || right_pressed_;
}

void MainWindow::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    map_widget_->updateMap(msg);
}

void MainWindow::updateROS()
{
    rclcpp::spin_some(ros_node_);
}
