#include <QApplication>
#include <rclcpp/rclcpp.hpp>
#include "ros2_qt_control_app/main_window.hpp"
#include <thread>

int main(int argc, char *argv[])
{
    // Initialize ROS2
    rclcpp::init(argc, argv);
    
    // Create ROS2 node
    auto node = std::make_shared<rclcpp::Node>("ros2_qt_control_app");
    
    // Initialize Qt
    QApplication app(argc, argv);
    app.setApplicationName("ROS2 Qt Control App");
    app.setOrganizationName("ROS2");
    
    // Create and show main window
    MainWindow window(node);
    window.show();
    
    // Run Qt event loop
    int result = app.exec();
    
    // Cleanup
    rclcpp::shutdown();
    
    return result;
}
