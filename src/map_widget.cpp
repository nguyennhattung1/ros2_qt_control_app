#include "ros2_qt_control_app/map_widget.hpp"
#include <QPainter>
#include <QPaintEvent>
#include <QWheelEvent>
#include <QMouseEvent>
#include <cmath>
#include <algorithm>

MapWidget::MapWidget(QWidget *parent)
    : QWidget(parent)
    , goal_x_(0.0)
    , goal_y_(0.0)
    , has_goal_pose_(false)
    , click_enabled_(false)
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
    
    // Auto-fit map to widget when first loaded
    fitMapToWidget();
    
    update();
}



void MapWidget::setGoalPose(double x, double y)
{
    goal_x_ = x;
    goal_y_ = y;
    has_goal_pose_ = true;
    update();
}

void MapWidget::clearGoalPose()
{
    has_goal_pose_ = false;
    update();
}

void MapWidget::setClickEnabled(bool enabled)
{
    click_enabled_ = enabled;
    if (enabled) {
        setCursor(Qt::CrossCursor);
    } else {
        setCursor(Qt::ArrowCursor);
    }
}



void MapWidget::fitMapToWidget()
{
    if (map_pixmap_.isNull()) return;
    
    // Calculate scale to fit map in widget
    double widget_width = width();
    double widget_height = height();
    
    if (widget_width <= 0 || widget_height <= 0) return;
    
    double scale_x = widget_width / map_pixmap_.width();
    double scale_y = widget_height / map_pixmap_.height();
    
    // Use the smaller scale to ensure map fits completely
    scale_ = std::min(scale_x, scale_y) * 0.9; // 0.9 to leave some margin
    
    // Center the map
    offset_ = QPointF(0, 0);
    
    update();
}

void MapWidget::resetView()
{
    fitMapToWidget();
}

void MapWidget::calculateOptimalScale()
{
    if (map_pixmap_.isNull()) return;
    
    // This function can be called to recalculate optimal scale
    // when widget is resized
    fitMapToWidget();
}



void MapWidget::clearMap()
{
    map_image_ = QImage();
    map_pixmap_ = QPixmap();
    current_map_.reset();
    has_goal_pose_ = false;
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
        

        
        // Draw goal position if available
        if (has_goal_pose_) {
            QPointF goal_pos = mapToWidget(goal_x_, goal_y_);
            
            // Draw goal as a red circle with arrow
            painter.setPen(QPen(Qt::red, 3));
            painter.setBrush(QBrush(Qt::red, Qt::SolidPattern));
            painter.drawEllipse(goal_pos, 12, 12);
            
            // Draw goal flag
            painter.setPen(QPen(Qt::darkRed, 2));
            painter.drawLine(goal_pos.x(), goal_pos.y() - 12, goal_pos.x(), goal_pos.y() - 30);
            painter.setBrush(QBrush(Qt::red, Qt::SolidPattern));
            QPointF flag_points[] = {
                QPointF(goal_pos.x(), goal_pos.y() - 30),
                QPointF(goal_pos.x() + 15, goal_pos.y() - 25),
                QPointF(goal_pos.x(), goal_pos.y() - 20)
            };
            painter.drawPolygon(flag_points, 3);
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
    painter.drawText(10, height() - 20, "Mouse: Drag to pan, Scroll to zoom | Fit: F | Reset: R");
}

void MapWidget::resizeEvent(QResizeEvent *event)
{
    QWidget::resizeEvent(event);
    
    // Recalculate scale when widget is resized
    if (!map_pixmap_.isNull()) {
        calculateOptimalScale();
    }
    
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
        if (click_enabled_ && current_map_) {
            // Convert click position to map coordinates
            QPointF widget_pos = event->pos() - QPointF(width() / 2.0 + offset_.x(), height() / 2.0 + offset_.y());
            QPointF map_pos = widgetToMap(widget_pos);
            emit mapClicked(map_pos.x(), map_pos.y());
        } else {
            dragging_ = true;
            last_mouse_pos_ = event->pos();
        }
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
    if (!current_map_) {
        return QPointF(0, 0);
    }
    
    // Convert from map coordinates (meters) to map pixel coordinates
    double map_pixel_x = (map_x - map_origin_x_) / map_resolution_;
    double map_pixel_y = (map_y - map_origin_y_) / map_resolution_;
    
    // Convert from map pixel coordinates to widget coordinates
    // Map origin is at bottom-left, Qt origin is at top-left
    double widget_x = (map_pixel_x - map_width_ / 2.0) * scale_;
    double widget_y = (map_height_ / 2.0 - map_pixel_y) * scale_;  // Flip Y axis
    
    return QPointF(widget_x, widget_y);
}

QPointF MapWidget::widgetToMap(const QPointF& widget_point) const
{
    if (!current_map_) {
        return QPointF(0, 0);
    }
    
    // Convert from widget coordinates to map pixel coordinates
    double map_pixel_x = widget_point.x() / scale_ + map_width_ / 2.0;
    double map_pixel_y = map_height_ / 2.0 - widget_point.y() / scale_;  // Flip Y axis
    
    // Convert from map pixel coordinates to map coordinates (meters)
    double map_x = map_pixel_x * map_resolution_ + map_origin_x_;
    double map_y = map_pixel_y * map_resolution_ + map_origin_y_;
    
    return QPointF(map_x, map_y);
}




