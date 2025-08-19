#ifndef MAIN_WINDOW_HPP
#define MAIN_WINDOW_HPP

#include <QMainWindow>
#include <QTimer>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>

QT_BEGIN_NAMESPACE
class QLabel;
class QPushButton;
class QSlider;
class QGridLayout;
class QKeyEvent;
class QButtonGroup;
class QRadioButton;
class QGroupBox;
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
    void onModeChanged();
    void onSetGoalPressed();
    void onCancelGoalPressed();
    void onMapClicked(double x, double y);
    void onFitMapPressed();
    void onResetViewPressed();
    void updateROS();
    void publishContinuous();

private:
    void setupUI();
    void connectSignals();
    void publishVelocity();
    void updateControllingState();
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void sendNavigationGoal(double x, double y);
    void goalResponseCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr & goal_handle);
    void feedbackCallback(rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr, const std::shared_ptr<const nav2_msgs::action::NavigateToPose::Feedback> feedback);
    void resultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult & result);

    // ROS2 components
    std::shared_ptr<rclcpp::Node> ros_node_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SharedPtr navigation_client_;
    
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
    
    // Mode control
    QRadioButton *manual_mode_radio_;
    QRadioButton *navigation_mode_radio_;
    QButtonGroup *mode_group_;
    
    // Navigation control
    QGroupBox *manual_group_;
    QGroupBox *navigation_group_;
    QPushButton *set_goal_btn_;
    QPushButton *cancel_goal_btn_;
    QLabel *goal_status_label_;
    
    // Map control
    QPushButton *fit_map_btn_;
    QPushButton *reset_view_btn_;
    
    // Goal pose
    geometry_msgs::msg::PoseStamped current_goal_;
    bool goal_set_;
    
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
    
    // Navigation variables
    enum ControlMode { MANUAL, NAVIGATION };
    ControlMode current_mode_;
    bool navigation_in_progress_;
};

#endif // MAIN_WINDOW_HPP
