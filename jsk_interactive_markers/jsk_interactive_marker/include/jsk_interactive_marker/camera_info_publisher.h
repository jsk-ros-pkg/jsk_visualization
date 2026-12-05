// -*- mode: c++ -*-
/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2014, JSK Lab
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include "jsk_interactive_marker/ros1_ros2_compat.h"
#if ROS_VERSION_MAJOR != 1
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "jsk_interactive_marker/interactive_marker_helpers.h"
#include <yaml-cpp/yaml.h>
#include <boost/thread/mutex.hpp>
JSK_ROS1_ROS2_COMPAT_MSG_ALIAS(sensor_msgs, CameraInfo)
JSK_ROS1_ROS2_COMPAT_MSG_ALIAS(sensor_msgs, Image)
JSK_ROS1_ROS2_COMPAT_MSG_ALIAS(sensor_msgs, PointCloud2)
JSK_ROS1_ROS2_COMPAT_CONST_PTR_ALIAS(visualization_msgs, InteractiveMarkerFeedback)
#include <jsk_ros1_ros2_compat/const_ptr.h>
namespace jsk_interactive_marker
{
  // cfg/CameraInfoPublisher.cfg (dynamic_reconfigure on ROS 1), the
  // parameters ~width, ~height and ~f on ROS 2
  struct CameraInfoPublisherConfig
  {
    double width;
    double height;
    double f;
  };
}
#else
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>
#include <tf/transform_listener.h>
#include "jsk_interactive_marker/interactive_marker_helpers.h"
#include <dynamic_reconfigure/server.h>
#include "jsk_interactive_marker/CameraInfoPublisherConfig.h"
#include <yaml-cpp/yaml.h>
#endif

namespace jsk_interactive_marker
{
  class CameraInfoPublisher
  {
  public:
    typedef std::shared_ptr<CameraInfoPublisher> Ptr;
    typedef jsk_interactive_marker::CameraInfoPublisherConfig Config;
    CameraInfoPublisher();
    virtual ~CameraInfoPublisher();
  protected:
    ////////////////////////////////////////////////////////
    // methods
    ////////////////////////////////////////////////////////
#if ROS_VERSION_MAJOR != 1
    virtual void publishCameraInfo(const rclcpp::Time& stamp);
#else
    virtual void publishCameraInfo(const ros::Time& stamp);
#endif
    virtual void processFeedback(
      const visualization_msgs::InteractiveMarkerFeedbackConstPtr &feedback);
    virtual void initializeInteractiveMarker();
    virtual void pointcloudCallback(
      const sensor_msgs::PointCloud2::ConstPtr& msg);
    virtual void imageCallback(
      const sensor_msgs::Image::ConstPtr& msg);
    virtual void staticRateCallback(
      const ros::TimerEvent& event);
    virtual void configCallback(Config &config, uint32_t level);
    
    ////////////////////////////////////////////////////////
    // ROS variables
    ////////////////////////////////////////////////////////
#if ROS_VERSION_MAJOR != 1
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_camera_info_;
    rclcpp::SubscriptionBase::SharedPtr sub_sync_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr srv_;
    Config config_;
    boost::mutex mutex_;
    std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
#else
    ros::Publisher pub_camera_info_;
    ros::Subscriber sub_sync_;
    ros::Timer timer_;
    std::shared_ptr <dynamic_reconfigure::Server<Config> > srv_;
    boost::mutex mutex_;
    std::shared_ptr<interactive_markers::InteractiveMarkerServer> server_;
    std::shared_ptr<tf::TransformListener> tf_listener_;
#endif
    ////////////////////////////////////////////////////////
    // variables
    ////////////////////////////////////////////////////////
    std::string frame_id_;
    std::string parent_frame_id_;
    double width_;
    double height_;
    double f_;
    std::string yaml_filename_;
    YAML::Node camera_info_yaml_;
    geometry_msgs::Pose latest_pose_;
    
  private:
    
  };
}
