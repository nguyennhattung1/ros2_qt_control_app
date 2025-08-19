#ifndef MAIN_WINDOW_HPP
#define MAIN_WINDOW_HPP

#include <QMainWindow>
#include <QTimer>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

QT_BEGIN_NAMESPACE
class QLabel;
class QPushButton;
class QSlider;
class QGridLayout;
class QKeyEvent;
QT_END_NAMESPACE

class MapWidget;

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(std::shared_ptr<rclcpp::Node> node, QWidget *parent = nullptr);
    ~MainWindow();

protected:
    void keyPressEvent(QKeyEvent *event) override;
    void keyReleaseEvent(QKeyEvent *event) override;

private slots:
    void onForwardPressed();
    void onForwardReleased();
    void onBackwardPressed();
    void onBackwardReleased();
    void onLeftPressed();
    void onLeftReleased();
    void onRightPressed();
    void onRightReleased();
    void onStopPressed();
    void onSpeedChanged(int value);
    void onAngularSpeedChanged(int value);
    void updateROS();
    void publishContinuous();

private:
    void setupUI();
    void connectSignals();
    void publishVelocity();
    void updateControllingState();
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    // ROS2 components
    std::shared_ptr<rclcpp::Node> ros_node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    
    // Qt components
    MapWidget *map_widget_;
    QPushButton *forward_btn_;
    QPushButton *backward_btn_;
    QPushButton *left_btn_;
    QPushButton *right_btn_;
    QPushButton *stop_btn_;
    QSlider *speed_slider_;
    QSlider *angular_speed_slider_;
    QLabel *speed_label_;
    QLabel *angular_speed_label_;
    QLabel *status_label_;
    QTimer *ros_timer_;
    QTimer *publish_timer_;
    
    // Control variables
    double linear_velocity_;
    double angular_velocity_;
    double max_linear_speed_;
    double max_angular_speed_;
    bool forward_pressed_;
    bool backward_pressed_;
    bool left_pressed_;
    bool right_pressed_;
    bool is_controlling_; // Only publish when actively controlling
};

#endif // MAIN_WINDOW_HPP
