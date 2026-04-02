#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <radar_parser/msg/detection_msg.hpp>  // 请替换为实际的消息包名

#include <cmath>
#include <vector>
#include <cstdint>

class RadarToPointCloud2 : public rclcpp::Node
{
public:
  RadarToPointCloud2()
  : Node("radar_to_pointcloud2")
  {
    // 订阅雷达检测消息
    subscription_ = this->create_subscription<radar_parser::msg::DetectionMsg>(
      "/det_pub0", 10,
      std::bind(&RadarToPointCloud2::callback_det, this, std::placeholders::_1));

    // 发布 PointCloud2 消息
    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/det_pointcloud", 10);
  }

private:
  void callback_det(const radar_parser::msg::DetectionMsg::SharedPtr msg)
  {
    const size_t num_points = msg->f_range.size();
    if (num_points == 0) return;

    // 提取数组
    const auto &ranges = msg->f_range;
    const auto &azimuths = msg->f_azimuth_angle;
    const auto &elevations = msg->f_elevation_angle;

    // 可选字段（如果存在）
    const bool has_range_rate = !msg->f_range_rate.empty();
    const bool has_rcs = !msg->s_rcs.empty();
    const bool has_classification = !msg->u_classification.empty();

    // 极坐标转笛卡尔坐标（与 Python 代码保持一致）
    std::vector<float> x(num_points), y(num_points), z(num_points);
    for (size_t i = 0; i < num_points; ++i) {
      float r = ranges[i];
      float az = azimuths[i];
      float el = elevations[i];
      float cos_el = std::cos(el);
      float sin_el = std::sin(el);
      float cos_az = std::cos(az);
      float sin_az = std::sin(az);

      x[i] = r * cos_el * sin_az;
      y[i] = r * cos_el * cos_az;
      z[i] = r * sin_el;
    }

    // 构建 PointCloud2 消息
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header = msg->header;  // 复用原始消息的 header（注意 frame_id 等）
    cloud_msg.header.stamp = this->get_clock()->now();  // 可选：更新时间戳
    cloud_msg.height = 1;
    cloud_msg.width = num_points;
    cloud_msg.is_bigendian = false;
    cloud_msg.is_dense = true;  // 假设所有点都有效
    cloud_msg.header.frame_id = "radar_link";  // 请根据实际情况设置坐标系

    // 定义字段
    std::vector<sensor_msgs::msg::PointField> fields;
    int offset = 0;

    // x, y, z 三个必选字段
    fields.push_back(create_field("x", offset, sensor_msgs::msg::PointField::FLOAT32));
    offset += 4;
    fields.push_back(create_field("y", offset, sensor_msgs::msg::PointField::FLOAT32));
    offset += 4;
    fields.push_back(create_field("z", offset, sensor_msgs::msg::PointField::FLOAT32));
    offset += 4;

    // 可选字段
    if (has_range_rate) {
      fields.push_back(create_field("range_rate", offset, sensor_msgs::msg::PointField::FLOAT32));
      offset += 4;
    }
    if (has_rcs) {
      fields.push_back(create_field("rcs", offset, sensor_msgs::msg::PointField::INT8));
      offset += 1;
    }
    if (has_classification) {
      fields.push_back(create_field("classification", offset, sensor_msgs::msg::PointField::UINT8));
      offset += 1;
    }

    cloud_msg.fields = fields;
    cloud_msg.point_step = offset;               // 每个点的总字节数
    cloud_msg.row_step = cloud_msg.point_step * num_points;

    // 填充数据
    std::vector<uint8_t> data(cloud_msg.row_step);
    uint8_t *ptr = data.data();

    for (size_t i = 0; i < num_points; ++i) {
      // x, y, z
      memcpy(ptr, &x[i], 4); ptr += 4;
      memcpy(ptr, &y[i], 4); ptr += 4;
      memcpy(ptr, &z[i], 4); ptr += 4;

      // range_rate (如果存在)
      if (has_range_rate) {
        float rate = msg->f_range_rate[i];
        memcpy(ptr, &rate, 4); ptr += 4;
      }
      // rcs (如果存在)
      if (has_rcs) {
        int8_t rcs_val = msg->s_rcs[i];
        memcpy(ptr, &rcs_val, 1); ptr += 1;
      }
      // classification (如果存在)
      if (has_classification) {
        uint8_t class_val = msg->u_classification[i];
        memcpy(ptr, &class_val, 1); ptr += 1;
      }
    }

    cloud_msg.data = std::move(data);

    // 发布消息
    publisher_->publish(cloud_msg);
  }

  static sensor_msgs::msg::PointField create_field(const std::string &name, int offset, uint8_t datatype)
  {
    sensor_msgs::msg::PointField field;
    field.name = name;
    field.offset = offset;
    field.datatype = datatype;
    field.count = 1;
    return field;
  }

  rclcpp::Subscription<radar_parser::msg::DetectionMsg>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RadarToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}