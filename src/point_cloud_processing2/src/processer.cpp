// Copyright 2016 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <fstream>
#include <cmath>

class PointCloudSubscriber : public rclcpp::Node
{
public:
  PointCloudSubscriber()
  : Node("minimal_subscriber")
  {
    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/ouster/points", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      processCloud(*msg);
    });
    
  }

  void processCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    float max_range = 0.0f;
    //float max_val = 0.0f;

    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(msg, "z");
    
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      float x = *ix;
      float y = *iy;
      float z = *iz;

      // Max range
      float r = std::sqrt(x*x + y*y + z*z);
      if (r > max_range) max_range = r;

    }

    //RCLCPP_INFO(this->get_logger(), "Time: %.n", time);
    RCLCPP_INFO(this->get_logger(), "Max range: %.3f m", max_range);
  }

  private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_; 
};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudSubscriber>());
  rclcpp::shutdown();
  return 0;
}
