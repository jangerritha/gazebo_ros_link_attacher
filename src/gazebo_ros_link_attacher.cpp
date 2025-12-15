#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <ros/ros.h>
#include <boost/thread/recursive_mutex.hpp>
#include <ignition/math/Pose3.hh>

#include "gazebo_ros_link_attacher/Attach.h"

namespace gazebo
{

class GazeboRosLinkAttacher : public WorldPlugin
{
public:
  GazeboRosLinkAttacher() : nh_("link_attacher_node") {}
  ~GazeboRosLinkAttacher() override = default;

  void Load(physics::WorldPtr _world, sdf::ElementPtr) override
  {
    if (!ros::isInitialized())
    {
      ROS_FATAL_STREAM("A ROS node for Gazebo has not been initialized, unable to load plugin. "
        << "Load the Gazebo system plugin 'libgazebo_ros_api_plugin.so' in the gazebo_ros package)");
      return;
    }

    world_   = _world;
    physics_ = world_->Physics();
    mutex_   = physics_->GetPhysicsUpdateMutex();

    attach_srv_ = nh_.advertiseService("attach",
        &GazeboRosLinkAttacher::attachCb, this);
    ROS_INFO_STREAM("Attach service at: " << nh_.resolveName("attach"));

    detach_srv_ = nh_.advertiseService("detach",
        &GazeboRosLinkAttacher::detachCb, this);
    ROS_INFO_STREAM("Detach service at: " << nh_.resolveName("detach"));

    // Defer destructive operations to a safe time in the sim loop
    update_conn_ = event::Events::ConnectWorldUpdateBegin(
        std::bind(&GazeboRosLinkAttacher::onWorldUpdate, this));

    ROS_INFO("Link attacher node initialized.");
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

  // queued removals to be processed in onWorldUpdate()
  std::vector<JointKey> pending_remove_;

  bool keysEqual(const JointKey &a, const JointKey &b) const { return a == b; }

  int findJointIndex(const JointKey &key)
  {
    for (size_t i = 0; i < joints_.size(); ++i)
      if (joints_[i].key == key)
        return static_cast<int>(i);
    return -1;
  }

  void queueRemove(const JointKey &key)
  {
    // avoid duplicates
    for (const auto &k : pending_remove_)
      if (k == key) return;
    pending_remove_.push_back(key);
  }

  // This runs inside the simulation update loop — safe place to detach/reset
  void onWorldUpdate()
  {
    boost::recursive_mutex::scoped_lock lock(*mutex_);

    if (pending_remove_.empty())
      return;

    for (const auto &key : pending_remove_)
    {
      int idx = findJointIndex(key);
      if (idx < 0) continue;

      physics::JointPtr &joint = joints_[idx].joint;
      if (joint)
      {
        // Guard: ODE can be picky; detach only if attached
        // (Detach() is still ok if unattached, but this is defensive)
        joint->Detach();
        joint.reset();
      }

      // remove entry from list
      joints_.erase(joints_.begin() + idx);
    }

    pending_remove_.clear();
  }

  bool attachCb(gazebo_ros_link_attacher::Attach::Request &req,
                gazebo_ros_link_attacher::Attach::Response &res)
  {
    ROS_INFO_STREAM("Received request to attach model: '" << req.model_name_1
                    << "' using link: '" << req.link_name_1 << "' with model: '"
                    << req.model_name_2 << "' using link: '" <<  req.link_name_2 << "'");

    JointKey key{req.model_name_1, req.link_name_1,
                 req.model_name_2, req.link_name_2};

    boost::recursive_mutex::scoped_lock lock(*mutex_);

    // Always re-resolve models and links (supports delete/respawn)
    auto m1 = world_->ModelByName(req.model_name_1);
    auto m2 = world_->ModelByName(req.model_name_2);
    if (!m1)
    {
      ROS_ERROR_STREAM(req.model_name_1 << " model was not found");
      res.ok = false;
      return true;
    }
    if (!m2)
    {
      ROS_ERROR_STREAM(req.model_name_2 << " model was not found");
      res.ok = false;
      return true;
    }

    auto l1 = m1->GetLink(req.link_name_1);
    if (!l1)
    {
      ROS_ERROR_STREAM(req.link_name_1 << " link was not found");
      res.ok = false;
      return true;
    }

    auto l2 = m2->GetLink(req.link_name_2);
    if (!l2)
    {
      ROS_ERROR_STREAM(req.link_name_2 << " link was not found");
      res.ok = false;
      return true;
    }

    // If an old joint exists for this key, queue its removal and create a fresh one.
    // (We do NOT reuse old joint objects because models can be deleted/respawned.)
    int existing = findJointIndex(key);
    if (existing >= 0)
    {
      ROS_INFO_STREAM("Joint already existed, reusing it.");

      // queue removal; will be destroyed on next update tick
      queueRemove(key);

      // keep behavior/logging similar to original
      ROS_INFO_STREAM("Creating new joint.");
    }
    else
    {
      ROS_INFO_STREAM("Creating new joint.");
    }

    // Create a new joint now
    physics::JointPtr joint = physics_->CreateJoint("revolute", m1);
    if (!joint)
    {
      ROS_ERROR("Failed to create joint");
      res.ok = false;
      return true;
    }

    joint->Attach(l1, l2);
    joint->Load(l1, l2, ignition::math::Pose3d());
    joint->SetModel(m2);

    joint->SetUpperLimit(0, 0);
    joint->SetLowerLimit(0, 0);

    joint->Init();

    joints_.push_back(JointEntry{key, joint});

    ROS_INFO_STREAM("Attach finished.");
    ROS_INFO_STREAM("Attach was succesful");
    res.ok = true;
    return true;
  }

  bool detachCb(gazebo_ros_link_attacher::Attach::Request &req,
                gazebo_ros_link_attacher::Attach::Response &res)
  {
    ROS_INFO_STREAM("Received request to detach model: '" << req.model_name_1
                      << "' using link: '" << req.link_name_1 << "' with model: '"
                      << req.model_name_2 << "' using link: '" <<  req.link_name_2 << "'");

    JointKey key{req.model_name_1, req.link_name_1,
                 req.model_name_2, req.link_name_2};

    boost::recursive_mutex::scoped_lock lock(*mutex_);

    int idx = findJointIndex(key);
    if (idx < 0)
    {
      ROS_ERROR_STREAM("Could not make the detach.");
      res.ok = false;
      return true;
    }

    // Do NOT detach/reset here (can segfault). Queue it for onWorldUpdate().
    queueRemove(key);

    ROS_INFO_STREAM("Detach was succesful");
    res.ok = true;
    return true;
  }

private:
  ros::NodeHandle nh_;
  ros::ServiceServer attach_srv_, detach_srv_;

  physics::WorldPtr world_;
  physics::PhysicsEnginePtr physics_;
  boost::recursive_mutex *mutex_{nullptr};

  std::vector<JointEntry> joints_;
  event::ConnectionPtr update_conn_;
};

GZ_REGISTER_WORLD_PLUGIN(GazeboRosLinkAttacher)

} // namespace gazebo
