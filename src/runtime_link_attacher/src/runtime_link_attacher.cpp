#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <sdf/Element.hh>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>

#include "runtime_link_attacher/srv/attach_link.hpp"
#include "runtime_link_attacher/srv/detach_link.hpp"

namespace runtime_link_attacher
{

using AttachLink = runtime_link_attacher::srv::AttachLink;
using DetachLink = runtime_link_attacher::srv::DetachLink;

class RuntimeLinkAttacher final
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public: RuntimeLinkAttacher() = default;

  public: ~RuntimeLinkAttacher() override
  {
    if (this->executor)
    {
      this->executor->cancel();
    }

    if (this->spinThread.joinable())
    {
      this->spinThread.join();
    }

    if (this->ownsRclcppInit && rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  private: enum class RequestType
  {
    Attach,
    Detach
  };

  private: struct RequestResult
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool done{false};
    bool success{false};
    std::string message;
  };

  private: struct Request
  {
    RequestType type;
    std::string parentLink;
    std::string childLink;
    std::shared_ptr<RequestResult> result;
  };

  private: using RequestQueue = std::deque<Request>;

  public: void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager & /*_eventMgr*/) override
  {
    if (!_ecm.EntityHasComponentType(_entity, gz::sim::components::World::typeId))
    {
      gzerr << "RuntimeLinkAttacher should be attached to a <world> plugin."
            << std::endl;
      return;
    }

    if (const auto *worldName = _ecm.Component<gz::sim::components::Name>(_entity))
    {
      this->worldName = worldName->Data();
    }

    if (_sdf && _sdf->HasElement("ros_namespace"))
    {
      this->rosNamespace = _sdf->Get<std::string>("ros_namespace");
    }

    if (_sdf && _sdf->HasElement("service_timeout_sec"))
    {
      this->serviceTimeoutSec = _sdf->Get<double>("service_timeout_sec");
      if (this->serviceTimeoutSec <= 0.0)
      {
        this->serviceTimeoutSec = 2.0;
      }
    }

    try
    {
      int argc = 0;
      char **argv = nullptr;
      rclcpp::init(argc, argv);
      this->ownsRclcppInit = true;
    }
    catch (const std::exception &)
    {
      this->ownsRclcppInit = false;
    }

    auto options = rclcpp::NodeOptions();
    this->node = std::make_shared<rclcpp::Node>("runtime_link_attacher", this->rosNamespace, options);

    this->attachSrv = this->node->create_service<AttachLink>(
      "attach",
      [this](
          const std::shared_ptr<AttachLink::Request> request,
          std::shared_ptr<AttachLink::Response> response)
      {
        if (!request)
        {
          response->success = false;
          response->message = "Received null request";
          return;
        }

        if (request->parent_link.empty() || request->child_link.empty())
        {
          response->success = false;
          response->message = "parent_link and child_link must be non-empty";
          return;
        }

        bool success{false};
        std::string message;
        this->EnqueueAndWait(
          RequestType::Attach,
          request->parent_link,
          request->child_link,
          success,
          message);

        response->success = success;
        response->message = message;
      });

    this->detachSrv = this->node->create_service<DetachLink>(
      "detach",
      [this](
          const std::shared_ptr<DetachLink::Request> request,
          std::shared_ptr<DetachLink::Response> response)
      {
        if (!request)
        {
          response->success = false;
          response->message = "Received null request";
          return;
        }

        if (request->parent_link.empty() || request->child_link.empty())
        {
          response->success = false;
          response->message = "parent_link and child_link must be non-empty";
          return;
        }

        bool success{false};
        std::string message;
        this->EnqueueAndWait(
          RequestType::Detach,
          request->parent_link,
          request->child_link,
          success,
          message);

        response->success = success;
        response->message = message;
      });

    this->executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    this->executor->add_node(this->node);

    this->spinThread = std::thread([this]()
    {
      this->executor->spin();
    });

    this->configured = true;
    gzmsg << "RuntimeLinkAttacher services ready at namespace ['"
          << this->rosNamespace << "']" << std::endl;
  }

  public: void PreUpdate(
      const gz::sim::UpdateInfo & /*_info*/,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->configured)
    {
      return;
    }

    this->CleanupStaleAttachments(_ecm);

    RequestQueue localQueue;
    {
      std::lock_guard<std::mutex> lock(this->queueMutex);
      localQueue.swap(this->requestQueue);
    }

    for (auto &request : localQueue)
    {
      bool success{false};
      std::string message;

      if (request.type == RequestType::Attach)
      {
        std::tie(success, message) = this->HandleAttach(
          _ecm, request.parentLink, request.childLink);
      }
      else
      {
        std::tie(success, message) = this->HandleDetach(
          _ecm, request.parentLink, request.childLink);
      }

      {
        std::lock_guard<std::mutex> lock(request.result->mutex);
        request.result->success = success;
        request.result->message = message;
        request.result->done = true;
      }
      request.result->cv.notify_all();
    }
  }

  private: void EnqueueAndWait(
      RequestType _type,
      const std::string &_parent,
      const std::string &_child,
      bool &_success,
      std::string &_message)
  {
    auto result = std::make_shared<RequestResult>();
    {
      std::lock_guard<std::mutex> lock(this->queueMutex);
      this->requestQueue.push_back(Request{_type, _parent, _child, result});
    }

    std::unique_lock<std::mutex> lock(result->mutex);
    const auto timeout = std::chrono::duration<double>(this->serviceTimeoutSec);
    const bool done = result->cv.wait_for(lock, timeout, [&result]()
    {
      return result->done;
    });

    if (!done)
    {
      _success = false;
      _message = "Timed out waiting for simulation update. Is Gazebo paused?";
      return;
    }

    _success = result->success;
    _message = result->message;
  }

  private: std::optional<gz::sim::Entity> ResolveLink(
      const std::string &_name,
      const gz::sim::EntityComponentManager &_ecm) const
  {
    // Gazebo Harmonic may index spawned robot links with the world scope
    // included (world::model::link), while callers naturally provide
    // model::link. Try both forms; never fall back to a suffix-only match,
    // which could attach a workpiece to the wrong robot in a multi-model world.
    std::vector<std::string> candidates;
    candidates.push_back(_name);
    if (!this->worldName.empty())
    {
      candidates.push_back(this->worldName + "::" + _name);
    }
    candidates.push_back("world::" + _name);

    for (const auto &candidate : candidates)
    {
      auto entities = gz::sim::entitiesFromScopedName(candidate, _ecm);
      for (const auto entity : entities)
      {
        if (_ecm.EntityHasComponentType(entity, gz::sim::components::Link::typeId))
        {
          return entity;
        }
      }
    }
    return std::nullopt;
  }

  private: static std::string AttachmentKey(
      const std::string &_parentScoped,
      const std::string &_childScoped)
  {
    return _parentScoped + "->" + _childScoped;
  }

  private: static bool ScopedNameMatches(
      const std::string &_full,
      const std::string &_query)
  {
    if (_full == _query)
    {
      return true;
    }

    if (_query.size() >= _full.size())
    {
      return false;
    }

    const auto pos = _full.rfind(_query);
    if (pos == std::string::npos)
    {
      return false;
    }

    if (pos + _query.size() != _full.size())
    {
      return false;
    }

    return pos == 0 || (pos >= 2 && _full[pos - 1] == ':' && _full[pos - 2] == ':');
  }

  private: void CleanupStaleAttachments(
      const gz::sim::EntityComponentManager &_ecm)
  {
    for (auto it = this->attachments.begin(); it != this->attachments.end(); )
    {
      if (!_ecm.HasEntity(it->second))
      {
        it = this->attachments.erase(it);
      }
      else
      {
        ++it;
      }
    }
  }

  private: std::pair<bool, std::string> HandleAttach(
      gz::sim::EntityComponentManager &_ecm,
      const std::string &_parent,
      const std::string &_child)
  {
    auto parentEntity = this->ResolveLink(_parent, _ecm);
    if (!parentEntity.has_value())
    {
      return {false, "Failed to resolve parent link: '" + _parent + "'"};
    }

    auto childEntity = this->ResolveLink(_child, _ecm);
    if (!childEntity.has_value())
    {
      return {false, "Failed to resolve child link: '" + _child + "'"};
    }

    const auto parentScoped = gz::sim::scopedName(*parentEntity, _ecm, "::", false);
    const auto childScoped = gz::sim::scopedName(*childEntity, _ecm, "::", false);

    // A detachable fixed joint must connect links belonging to two distinct
    // models. Connecting links in one model would create a kinematic loop.
    const auto parentModel = parentScoped.substr(0, parentScoped.rfind("::"));
    const auto childModel = childScoped.substr(0, childScoped.rfind("::"));
    if (parentModel.empty() || childModel.empty() || parentModel == childModel)
    {
      return {false, "Attach requires links from two different models: parent='" +
        parentScoped + "', child='" + childScoped + "'"};
    }

    const auto key = AttachmentKey(parentScoped, childScoped);

    const auto existing = this->attachments.find(key);
    if (existing != this->attachments.end() && _ecm.HasEntity(existing->second))
    {
      return {false, "Links are already attached"};
    }

    gz::sim::components::DetachableJointInfo info;
    info.parentLink = *parentEntity;
    info.childLink = *childEntity;
    info.jointType = "fixed";

    const auto detachableJointEntity = _ecm.CreateEntity();
    const auto componentCreated = _ecm.CreateComponent(
      detachableJointEntity, gz::sim::components::DetachableJoint(info));

    if (detachableJointEntity == gz::sim::kNullEntity ||
        !componentCreated ||
        !_ecm.HasEntity(detachableJointEntity) ||
        !_ecm.Component<gz::sim::components::DetachableJoint>(detachableJointEntity))
    {
      if (detachableJointEntity != gz::sim::kNullEntity &&
          _ecm.HasEntity(detachableJointEntity))
      {
        _ecm.RequestRemoveEntity(detachableJointEntity);
      }
      return {false, "Gazebo failed to register the DetachableJoint component"};
    }

    this->attachments[key] = detachableJointEntity;

    // The component is consumed by Gazebo's physics system on the simulation
    // update following this callback. The service acknowledges registration,
    // not a measured displacement test; the pick controller must still verify
    // that the workpiece follows the arm during the lift stage.
    return {
      true,
      "DetachableJoint registered for '" + parentScoped + "' -> '" +
        childScoped + "'; physics constraint is applied on the next simulation update"
    };
  }

  private: std::pair<bool, std::string> HandleDetach(
      gz::sim::EntityComponentManager &_ecm,
      const std::string &_parent,
      const std::string &_child)
  {
    std::vector<std::string> matches;
    matches.reserve(this->attachments.size());

    for (const auto &item : this->attachments)
    {
      const auto separatorPos = item.first.find("->");
      if (separatorPos == std::string::npos)
      {
        continue;
      }

      const std::string parentScoped = item.first.substr(0, separatorPos);
      const std::string childScoped = item.first.substr(separatorPos + 2);

      if (ScopedNameMatches(parentScoped, _parent) &&
          ScopedNameMatches(childScoped, _child))
      {
        matches.push_back(item.first);
      }
    }

    if (matches.empty())
    {
      return {
        false,
        "No matching attachment found for parent='" + _parent + "', child='" + _child + "'"
      };
    }

    if (matches.size() > 1)
    {
      return {
        false,
        "Detach request is ambiguous. Use more specific scoped link names."
      };
    }

    const auto &key = matches.front();
    auto it = this->attachments.find(key);
    if (it == this->attachments.end())
    {
      return {false, "Attachment map changed before detach could complete"};
    }

    _ecm.RequestRemoveEntity(it->second);
    this->attachments.erase(it);

    return {true, "Detached link pair"};
  }

  private: bool configured{false};
  private: bool ownsRclcppInit{false};
  private: std::string worldName;
  private: std::string rosNamespace{"/runtime_link_attacher"};
  private: double serviceTimeoutSec{2.0};

  private: std::shared_ptr<rclcpp::Node> node;
  private: std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  private: rclcpp::Service<AttachLink>::SharedPtr attachSrv;
  private: rclcpp::Service<DetachLink>::SharedPtr detachSrv;
  private: std::thread spinThread;

  private: std::mutex queueMutex;
  private: RequestQueue requestQueue;

  private: std::unordered_map<std::string, gz::sim::Entity> attachments;
};

}  // namespace runtime_link_attacher

GZ_ADD_PLUGIN(
  runtime_link_attacher::RuntimeLinkAttacher,
  gz::sim::System,
  runtime_link_attacher::RuntimeLinkAttacher::ISystemConfigure,
  runtime_link_attacher::RuntimeLinkAttacher::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
  runtime_link_attacher::RuntimeLinkAttacher,
  "runtime_link_attacher::RuntimeLinkAttacher")
