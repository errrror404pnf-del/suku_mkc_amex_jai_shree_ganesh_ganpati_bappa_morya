
#include <uuv_sensor_ros_plugins/DVLROSPlugin.h>
#include <sensor_msgs/msg/range.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/exceptions.h>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Vector3.hh>
#include <ignition/math/Quaternion.hh>
#include <vector>
#include <cmath>
#include <tf2_ros/create_timer_ros.h>
#include <rclcpp/qos.hpp>

namespace gazebo
{
/////////////////////////////////////////////////
DVLROSPlugin::DVLROSPlugin() : ROSBaseModelPlugin()
{
  this->beamTransformsInitialized = false;
}

/////////////////////////////////////////////////
DVLROSPlugin::~DVLROSPlugin()
{ }

/////////////////////////////////////////////////
void DVLROSPlugin::Load(physics::ModelPtr _model, sdf::ElementPtr _sdf)
{
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  using std::placeholders::_4;

  ROSBaseModelPlugin::Load(_model, _sdf);

  myBuffer.reset(new tf2_ros::Buffer(myRosNode->get_clock()));
  myTransformListener.reset(new tf2_ros::TransformListener(*myBuffer, myRosNode, false));
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    myRosNode->get_node_base_interface(),
    myRosNode->get_node_timers_interface()
  );
  myBuffer->setCreateTimerInterface(timer_interface);
  myBuffer->setUsingDedicatedThread(true);

  // Load the link names for all the beams
  std::string beamLinkName;
  GetSDFParam<std::string>(_sdf, "beam_link_name_0", beamLinkName, "");
  GZ_ASSERT(!beamLinkName.empty(), "Beam 0 link name empty");
  this->beamsLinkNames.push_back(beamLinkName);

  GetSDFParam<std::string>(_sdf, "beam_link_name_1", beamLinkName, "");
  GZ_ASSERT(!beamLinkName.empty(), "Beam 1 link name empty");
  this->beamsLinkNames.push_back(beamLinkName);

  GetSDFParam<std::string>(_sdf, "beam_link_name_2", beamLinkName, "");
  GZ_ASSERT(!beamLinkName.empty(), "Beam 2 link name empty");
  this->beamsLinkNames.push_back(beamLinkName);

  GetSDFParam<std::string>(_sdf, "beam_link_name_3", beamLinkName, "");
  GZ_ASSERT(!beamLinkName.empty(), "Beam 3 link name empty");
  this->beamsLinkNames.push_back(beamLinkName);

  // Load the beam output topic names
  std::string beamTopic;
  GetSDFParam<std::string>(_sdf, "beam_topic_0", beamTopic, "");
  GZ_ASSERT(!beamTopic.empty(), "Beam 0 topic name empty");
  this->beamTopics.push_back(beamTopic);

  GetSDFParam<std::string>(_sdf, "beam_topic_1", beamTopic, "");
  GZ_ASSERT(!beamTopic.empty(), "Beam 1 topic name empty");
  this->beamTopics.push_back(beamTopic);

  GetSDFParam<std::string>(_sdf, "beam_topic_2", beamTopic, "");
  GZ_ASSERT(!beamTopic.empty(), "Beam 2 topic name empty");
  this->beamTopics.push_back(beamTopic);

  GetSDFParam<std::string>(_sdf, "beam_topic_3", beamTopic, "");
  GZ_ASSERT(!beamTopic.empty(), "Beam 3 topic name empty");
  this->beamTopics.push_back(beamTopic);

  // Define qos for subscribers
  rmw_qos_profile_t qos_profile = rmw_qos_profile_default;
  qos_profile.history=RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  qos_profile.depth=10;
  qos_profile.reliability=RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  qos_profile.durability=RMW_QOS_POLICY_DURABILITY_VOLATILE;

  // Create beam subscribers
  this->beamSub0.reset(new message_filters::Subscriber<sensor_msgs::msg::Range>(
    myRosNode, this->beamTopics[0], qos_profile));
  this->beamSub1.reset(new message_filters::Subscriber<sensor_msgs::msg::Range>(
    myRosNode, this->beamTopics[1], qos_profile));
  this->beamSub2.reset(new message_filters::Subscriber<sensor_msgs::msg::Range>(
    myRosNode, this->beamTopics[2], qos_profile));
  this->beamSub3.reset(new message_filters::Subscriber<sensor_msgs::msg::Range>(
    myRosNode, this->beamTopics[3], qos_profile));

  for (int i = 0; i < 4; i++)
    this->dvlBeamMsgs.push_back(uuv_sensor_ros_plugins_msgs::msg::DVLBeam());

  // Synchronize the beam topics
  this->syncBeamMessages.reset(new message_filters::TimeSynchronizer<
    sensor_msgs::msg::Range, sensor_msgs::msg::Range,
    sensor_msgs::msg::Range, sensor_msgs::msg::Range>(
      *this->beamSub0.get(), *this->beamSub1.get(), *this->beamSub2.get(),
      *this->beamSub3.get(), 10));

  // Set synchronized callback function for the DVL beams
  this->syncBeamMessages->registerCallback(
    std::bind(&DVLROSPlugin::OnBeamCallback, this, _1, _2, _3, _4));

  // Initialize the default DVL output
  this->rosSensorOutputPub =
    myRosNode->create_publisher<uuv_sensor_ros_plugins_msgs::msg::DVL>(
      this->sensorOutputTopic, 1);

  this->twistPub =
    myRosNode->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      this->sensorOutputTopic + "_twist", 1);

  // Initialize ROS messages headers
  if (this->enableLocalNEDFrame)
  {
    this->dvlROSMsg.header.frame_id = this->tfLocalNEDFrameMsg.child_frame_id;
    this->twistROSMsg.header.frame_id = this->tfLocalNEDFrameMsg.child_frame_id;
  }
  else
  {
    this->dvlROSMsg.header.frame_id = this->link->GetName();
    this->twistROSMsg.header.frame_id = this->link->GetName();
  }

  double variance = this->noiseSigma * this->noiseSigma;
  for (int i = 0; i < 9; i++)
      this->dvlROSMsg.velocity_covariance[i] = 0.0;
  this->dvlROSMsg.velocity_covariance[0] = variance;
  this->dvlROSMsg.velocity_covariance[4] = variance;
  this->dvlROSMsg.velocity_covariance[8] = variance;

  for (int i = 0; i < 36; i++)
    this->twistROSMsg.twist.covariance[i] = 0.0;
  this->twistROSMsg.twist.covariance[0] = variance;
  this->twistROSMsg.twist.covariance[7] = variance;
  this->twistROSMsg.twist.covariance[14] = variance;
  this->twistROSMsg.twist.covariance[21] = -1;
  this->twistROSMsg.twist.covariance[28] = -1;
  this->twistROSMsg.twist.covariance[35] = -1;
}

/////////////////////////////////////////////////
bool DVLROSPlugin::OnUpdate(const common::UpdateInfo& _info)
{
  // Publish sensor state
  this->PublishState();

  if (!this->EnableMeasurement(_info))
    return false;

  if (this->enableLocalNEDFrame)
    this->SendLocalNEDTransform();

  if (!this->UpdateBeamTransforms())
    return false;

  // Calculate beam velocity measurements
  Eigen::MatrixXd beamMatrix(this->beamPoses.size(), 3);
  Eigen::VectorXd measurements(this->beamPoses.size());

  for (size_t i = 0; i < this->beamPoses.size(); ++i)
  {
    ignition::math::Vector3d beamDir = 
      this->beamPoses[i].Rot().RotateVector(ignition::math::Vector3d(0, 0, 1));

    ignition::math::Vector3d bodyVel;
#if GAZEBO_MAJOR_VERSION >= 8
    bodyVel = this->link->RelativeLinearVel();
#else
    bodyVel = this->link->GetRelativeLinearVel().Ign();
#endif

    double beamVel = bodyVel.Dot(beamDir);
    beamVel += this->GetGaussianNoise(this->noiseAmp);

    measurements(i) = beamVel;
    beamMatrix(i, 0) = beamDir.X();
    beamMatrix(i, 1) = beamDir.Y();
    beamMatrix(i, 2) = beamDir.Z();
  }
std::cout << "beamMatrix:\n" << beamMatrix << std::endl;
std::cout << "measurements:\n" << measurements.transpose() << std::endl;

  // Solve least squares: beamMatrix * velocity = measurements
  Eigen::Vector3d estimatedVel = 
    (beamMatrix.transpose() * beamMatrix).ldlt().solve(beamMatrix.transpose() * measurements);

  ignition::math::Vector3d bodyVel(estimatedVel[0], estimatedVel[1], estimatedVel[2]);

  if (this->enableLocalNEDFrame)
    bodyVel = this->localNEDFrame.Rot().RotateVector(bodyVel);

  // Publish ROS DVL message
  this->dvlROSMsg.header.stamp.sec = _info.simTime.sec;
  this->dvlROSMsg.header.stamp.nanosec = _info.simTime.nsec;
  this->dvlROSMsg.altitude = this->altitude;
  this->dvlROSMsg.beams = this->dvlBeamMsgs;
  this->dvlROSMsg.velocity.x = bodyVel.X();
  this->dvlROSMsg.velocity.y = bodyVel.Y();
  this->dvlROSMsg.velocity.z = bodyVel.Z();
  this->rosSensorOutputPub->publish(this->dvlROSMsg);

  // Publish Twist message
  this->twistROSMsg.header.stamp = this->dvlROSMsg.header.stamp;
  this->twistROSMsg.twist.twist.linear.x = bodyVel.X();
  this->twistROSMsg.twist.twist.linear.y = bodyVel.Y();
  this->twistROSMsg.twist.twist.linear.z = bodyVel.Z();
  this->twistPub->publish(this->twistROSMsg);

  return true;
}

/////////////////////////////////////////////////
void DVLROSPlugin::OnBeamCallback(
  const sensor_msgs::msg::Range::ConstSharedPtr& _range0,
  const sensor_msgs::msg::Range::ConstSharedPtr& _range1,
  const sensor_msgs::msg::Range::ConstSharedPtr& _range2,
  const sensor_msgs::msg::Range::ConstSharedPtr& _range3)
{
  // Check if all beams are out of range (min or max)
  if ((_range0->range == _range0->min_range &&
       _range1->range == _range1->min_range &&
       _range2->range == _range2->min_range &&
       _range3->range == _range3->min_range) ||
      (_range0->range == _range0->max_range &&
       _range1->range == _range1->max_range &&
       _range2->range == _range2->max_range &&
       _range3->range == _range3->max_range))
  {
    this->altitude = ALTITUDE_OUT_OF_RANGE;
    return;
  }

  // Ensure beamPoses are valid and updated
  if (this->beamPoses.size() != 4) {
    this->altitude = ALTITUDE_OUT_OF_RANGE;
    return;
  }

  ignition::math::Vector3d worldDown(0, 0, -1); // Down direction in world frame
  double totalAltitude = 0.0;
  size_t validBeams = 0;
  const sensor_msgs::msg::Range::ConstSharedPtr ranges[4] = {_range0, _range1, _range2, _range3};

  for (size_t i = 0; i < 4; ++i) {
    ignition::math::Vector3d beamDirWorld = this->beamPoses[i].Rot().RotateVector(ignition::math::Vector3d::UnitZ);
    double cosTheta = beamDirWorld.Dot(worldDown);

    if (cosTheta > 0.05) {
      double verticalComponent = ranges[i]->range * cosTheta;
      totalAltitude += verticalComponent;
      validBeams++;
    }

    this->dvlBeamMsgs[i].range = ranges[i]->range;
  }

  if (validBeams > 0) {
    this->altitude = totalAltitude / validBeams;
  } else {
    this->altitude = ALTITUDE_OUT_OF_RANGE;
  }
}

/////////////////////////////////////////////////
bool DVLROSPlugin::UpdateBeamTransforms()
{
  this->beamPoses.clear();

  geometry_msgs::msg::TransformStamped beamTransform;
  std::string targetFrame, sourceFrame;
  bool success = true;

  for (size_t i = 0; i < this->beamsLinkNames.size(); i++)
  {
    sourceFrame = this->beamsLinkNames[i];
    if (!this->enableLocalNEDFrame)
      targetFrame = this->link->GetName();
    else
      targetFrame = tfLocalNEDFrameMsg.child_frame_id;
    try
    {
      beamTransform = myBuffer->lookupTransform(
        targetFrame, sourceFrame, rclcpp::Time(0));
    }
    catch(tf2::TransformException &ex)
    {
      success = false;
      break;
    }

    ignition::math::Pose3d pose;
    pose.Pos() = ignition::math::Vector3d(
      beamTransform.transform.translation.x,
      beamTransform.transform.translation.y,
      beamTransform.transform.translation.z);
    pose.Rot() = ignition::math::Quaterniond(
      beamTransform.transform.rotation.w,
      beamTransform.transform.rotation.x,
      beamTransform.transform.rotation.y,
      beamTransform.transform.rotation.z);

    this->dvlBeamMsgs[i].pose = geometry_msgs::msg::PoseStamped();
    this->dvlBeamMsgs[i].pose.header.stamp = myRosNode->now();
    this->dvlBeamMsgs[i].pose.header.frame_id = sourceFrame;

    this->dvlBeamMsgs[i].pose.pose.position.x = beamTransform.transform.translation.x;
    this->dvlBeamMsgs[i].pose.pose.position.y = beamTransform.transform.translation.y;
    this->dvlBeamMsgs[i].pose.pose.position.z = beamTransform.transform.translation.z;

    this->dvlBeamMsgs[i].pose.pose.orientation.x = beamTransform.transform.rotation.x;
    this->dvlBeamMsgs[i].pose.pose.orientation.y = beamTransform.transform.rotation.y;
    this->dvlBeamMsgs[i].pose.pose.orientation.z = beamTransform.transform.rotation.z;
    this->dvlBeamMsgs[i].pose.pose.orientation.w = beamTransform.transform.rotation.w;

    this->beamPoses.push_back(pose);
  }
  return success && (this->beamPoses.size() == this->beamsLinkNames.size());
}

/////////////////////////////////////////////////
GZ_REGISTER_MODEL_PLUGIN(DVLROSPlugin)
} // namespace gazebo
