#ifndef MAP_WIDGET_HPP
#define MAP_WIDGET_HPP

#include <QWidget>
#include <QImage>
#include <QPixmap>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <vector>

class MapWidget : public QWidget
{
    Q_OBJECT

public:
    explicit MapWidget(QWidget *parent = nullptr);
    
    void updateMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void updateRobotPose(const geometry_msgs::msg::Pose& pose);
    void clearMap();

protected:
    void paintEvent(QPaintEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    QImage convertMapToImage(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    QPointF mapToWidget(double map_x, double map_y) const;
    QPointF widgetToMap(const QPointF& widget_point) const;
    
    // Map data
    QImage map_image_;
    QPixmap map_pixmap_;
    nav_msgs::msg::OccupancyGrid::SharedPtr current_map_;
    
    // Robot pose
    geometry_msgs::msg::Pose robot_pose_;
    bool has_robot_pose_;
    
    // Display parameters
    double scale_;
    QPointF offset_;
    bool dragging_;
    QPoint last_mouse_pos_;
    
    // Map parameters
    double map_resolution_;
    double map_origin_x_;
    double map_origin_y_;
    int map_width_;
    int map_height_;
};

#endif // MAP_WIDGET_HPP
