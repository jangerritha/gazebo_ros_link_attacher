#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <ros/ros.h>
#include <boost/thread/recursive_mutex.hpp>

#include "gazebo_ros_link_attacher/Attach.h"

namespace gazebo
{

class GazeboRosLinkAttacher : public WorldPlugin
{
public:
  GazeboRosLinkAttacher() : nh_("link_attacher_node") {}
  virtual ~GazeboRosLinkAttacher() {}

  void Load(physics::WorldPtr _world, sdf::ElementPtr) override
  {
    if (!ros::isInitialized())
    {
      ROS_FATAL("ROS is not initialized");
      return;
    }

    world_   = _world;
    physics_ = world_->Physics();
    mutex_   = physics_->GetPhysicsUpdateMutex();

    attach_srv_ = nh_.advertiseService("attach",
        &GazeboRosLinkAttacher::attachCb, this);
    detach_srv_ = nh_.advertiseService("detach",
        &GazeboRosLinkAttacher::detachCb, this);

    ROS_INFO("gazebo_ros_link_attacher loaded (robust version)");
  }

private:
  struct JointKey
  {
    std::string m1, l1, m2, l2;
    bool operator==(const JointKey &o) const
    {
      return m1 == o.m1 && l1 == o.l1 && m2 == o.m2 && l2 == o.l2;
    }
  };

  struct JointEntry
  {
    JointKey key;
    physics::JointPtr joint;
  };

  physics::JointPtr findJoint(const JointKey &key)
  {
    for (auto &j : joints_)
      if (j.key == key)
        return j.joint;
    return nullptr;
  }

  void removeJoint(const JointKey &key)
  {
    for (auto it = joints_.begin(); it != joints_.end(); ++it)
    {
      if (it->key == key)
      {
        if (it->joint)
        {
          it->joint->Detach();
          it->joint.reset();
        }
        joints_.erase(it);
        return;
      }
    }
  }

  bool attachCb(gazebo_ros_link_attacher::Attach::Request &req,
                gazebo_ros_link_attacher::Attach::Response &res)
  {
    JointKey key{req.model_name_1, req.link_name_1,
                 req.model_name_2, req.link_name_2};

    boost::recursive_mutex::scoped_lock lock(*mutex_);

    // Always re-resolve models and links
    auto m1 = world_->ModelByName(req.model_name_1);
    auto m2 = world_->ModelByName(req.model_name_2);

    if (!m1 || !m2)
    {
      ROS_ERROR("Attach failed: model not found");
      res.ok = false;
      return true;
    }

    auto l1 = m1->GetLink(req.link_name_1);
    auto l2 = m2->GetLink(req.link_name_2);

    if (!l1 || !l2)
    {
      ROS_ERROR("Attach failed: link not found");
      res.ok = false;
      return true;
    }

    // Remove any stale joint first
    removeJoint(key);

    physics::JointPtr joint = physics_->CreateJoint("fixed", m1);
    if (!joint)
    {
      ROS_ERROR("Failed to create joint");
      res.ok = false;
      return true;
    }

    joint->Attach(l1, l2);
    joint->Load(l1, l2, ignition::math::Pose3d());
    joint->SetModel(m2);
    joint->Init();

    joints_.push_back({key, joint});

    ROS_INFO("Attach successful");
    res.ok = true;
    return true;
  }

  bool detachCb(gazebo_ros_link_attacher::Attach::Request &req,
                gazebo_ros_link_attacher::Attach::Response &res)
  {
    JointKey key{req.model_name_1, req.link_name_1,
                 req.model_name_2, req.link_name_2};

    boost::recursive_mutex::scoped_lock lock(*mutex_);
    removeJoint(key);

    ROS_INFO("Detach successful");
    res.ok = true;
    return true;
  }

private:
  ros::NodeHandle nh_;
  ros::ServiceServer attach_srv_, detach_srv_;

  physics::WorldPtr world_;
  physics::PhysicsEnginePtr physics_;
  boost::recursive_mutex *mutex_;

  std::vector<JointEntry> joints_;
};

GZ_REGISTER_WORLD_PLUGIN(GazeboRosLinkAttacher)

}  // namespace gazebo
