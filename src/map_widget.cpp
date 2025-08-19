#include "ros2_qt_control_app/map_widget.hpp"
#include <QPainter>
#include <QPaintEvent>
#include <QWheelEvent>
#include <QMouseEvent>
#include <cmath>

MapWidget::MapWidget(QWidget *parent)
    : QWidget(parent)
    , has_robot_pose_(false)
    , scale_(1.0)
    , offset_(0, 0)
    , dragging_(false)
    , map_resolution_(0.05)
    , map_origin_x_(0.0)
    , map_origin_y_(0.0)
    , map_width_(0)
    , map_height_(0)
{
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
}

void MapWidget::updateMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    if (!msg) return;
    
    current_map_ = msg;
    map_width_ = msg->info.width;
    map_height_ = msg->info.height;
    map_resolution_ = msg->info.resolution;
    map_origin_x_ = msg->info.origin.position.x;
    map_origin_y_ = msg->info.origin.position.y;
    
    map_image_ = convertMapToImage(msg);
    map_pixmap_ = QPixmap::fromImage(map_image_);
    
    update();
}

void MapWidget::updateRobotPose(const geometry_msgs::msg::Pose& pose)
{
    robot_pose_ = pose;
    has_robot_pose_ = true;
    update();
}

void MapWidget::clearMap()
{
    map_image_ = QImage();
    map_pixmap_ = QPixmap();
    current_map_.reset();
    has_robot_pose_ = false;
    update();
}

QImage MapWidget::convertMapToImage(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    QImage image(msg->info.width, msg->info.height, QImage::Format_RGB32);
    
    for (unsigned int y = 0; y < msg->info.height; ++y) {
        for (unsigned int x = 0; x < msg->info.width; ++x) {
            int index = x + y * msg->info.width;
            int8_t value = msg->data[index];
            
            QRgb color;
            if (value == -1) {
                // Unknown - gray
                color = qRgb(128, 128, 128);
            } else if (value == 0) {
                // Free space - white
                color = qRgb(255, 255, 255);
            } else {
                // Occupied - black (scale darkness based on probability)
                int gray = 255 - (value * 255 / 100);
                color = qRgb(gray, gray, gray);
            }
            
            // Qt images have origin at top-left, ROS maps at bottom-left
            // So we need to flip the y-coordinate
            image.setPixel(x, msg->info.height - 1 - y, color);
        }
    }
    
    return image;
}

void MapWidget::paintEvent(QPaintEvent*)
{
    QPainter painter(this);
    painter.fillRect(rect(), Qt::lightGray);
    
    if (!map_pixmap_.isNull()) {
        painter.save();
        
        // Apply transformations
        painter.translate(width() / 2.0 + offset_.x(), height() / 2.0 + offset_.y());
        painter.scale(scale_, scale_);
        
        // Draw map centered
        painter.drawPixmap(-map_pixmap_.width() / 2, -map_pixmap_.height() / 2, map_pixmap_);
        
        // Draw robot position if available
        if (has_robot_pose_) {
            QPointF robot_pos = mapToWidget(robot_pose_.position.x, robot_pose_.position.y);
            
            // Draw robot as a blue circle with direction arrow
            painter.setPen(QPen(Qt::blue, 3));
            painter.setBrush(QBrush(Qt::blue, Qt::SolidPattern));
            painter.drawEllipse(robot_pos, 10, 10);
            
            // Draw direction arrow
            // Extract yaw from quaternion
            double yaw = std::atan2(2.0 * (robot_pose_.orientation.w * robot_pose_.orientation.z + 
                                          robot_pose_.orientation.x * robot_pose_.orientation.y),
                                   1.0 - 2.0 * (robot_pose_.orientation.y * robot_pose_.orientation.y + 
                                               robot_pose_.orientation.z * robot_pose_.orientation.z));
            
            double arrow_length = 20;
            QPointF arrow_end(robot_pos.x() + arrow_length * std::cos(yaw),
                            robot_pos.y() + arrow_length * std::sin(yaw));
            painter.setPen(QPen(Qt::yellow, 3));
            painter.drawLine(robot_pos, arrow_end);
        }
        
        painter.restore();
    } else {
        // No map available message
        painter.setPen(Qt::black);
        painter.setFont(QFont("Arial", 14));
        painter.drawText(rect(), Qt::AlignCenter, "Waiting for map data from /map topic...");
    }
    
    // Draw status information
    painter.setPen(Qt::black);
    painter.setFont(QFont("Arial", 10));
    QString info = QString("Scale: %1x | Resolution: %2 m/pixel")
                   .arg(scale_, 0, 'f', 2)
                   .arg(map_resolution_, 0, 'f', 3);
    painter.drawText(10, 20, info);
    
    if (current_map_) {
        QString map_info = QString("Map: %1x%2 pixels | Origin: (%3, %4)")
                          .arg(map_width_)
                          .arg(map_height_)
                          .arg(map_origin_x_, 0, 'f', 2)
                          .arg(map_origin_y_, 0, 'f', 2);
        painter.drawText(10, 40, map_info);
    }
    
    // Draw control hints
    painter.drawText(10, height() - 20, "Mouse: Drag to pan, Scroll to zoom");
}

void MapWidget::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    update();
}

void MapWidget::wheelEvent(QWheelEvent *event)
{
    double scale_factor = 1.15;
    if (event->angleDelta().y() > 0) {
        scale_ *= scale_factor;
    } else {
        scale_ /= scale_factor;
    }
    
    // Limit scale
    scale_ = std::max(0.1, std::min(10.0, scale_));
    
    update();
}

void MapWidget::mousePressEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        dragging_ = true;
        last_mouse_pos_ = event->pos();
    }
}

void MapWidget::mouseMoveEvent(QMouseEvent *event)
{
    if (dragging_) {
        QPoint delta = event->pos() - last_mouse_pos_;
        offset_ += QPointF(delta.x(), delta.y());
        last_mouse_pos_ = event->pos();
        update();
    }
}

void MapWidget::mouseReleaseEvent(QMouseEvent *event)
{
    if (event->button() == Qt::LeftButton) {
        dragging_ = false;
    }
}

QPointF MapWidget::mapToWidget(double map_x, double map_y) const
{
    // Convert from map coordinates to widget coordinates
    double pixel_x = (map_x - map_origin_x_) / map_resolution_;
    double pixel_y = (map_y - map_origin_y_) / map_resolution_;
    
    // Apply transformations
    pixel_x = pixel_x * scale_ - map_width_ * scale_ / 2.0;
    pixel_y = -pixel_y * scale_ + map_height_ * scale_ / 2.0;  // Flip y for Qt coordinate system
    
    return QPointF(pixel_x, pixel_y);
}

QPointF MapWidget::widgetToMap(const QPointF& widget_point) const
{
    // Reverse transformation from widget to map coordinates
    double pixel_x = (widget_point.x() + map_width_ * scale_ / 2.0) / scale_;
    double pixel_y = -(widget_point.y() - map_height_ * scale_ / 2.0) / scale_;
    
    double map_x = pixel_x * map_resolution_ + map_origin_x_;
    double map_y = pixel_y * map_resolution_ + map_origin_y_;
    
    return QPointF(map_x, map_y);
}
