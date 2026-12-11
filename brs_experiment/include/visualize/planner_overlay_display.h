#pragma once

#include <rviz/display.h>
#include <std_msgs/String.h>

#include <string>

namespace Ogre {
class Overlay;
class OverlayContainer;
class TextAreaOverlayElement;
}

namespace brs_experiment {
class PlannerOverlayDisplay : public rviz::Display {
  Q_OBJECT
 public:
  PlannerOverlayDisplay() = default;
  ~PlannerOverlayDisplay() override;
 protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;
 private:
  void Callback(const std_msgs::String::ConstPtr& message);
  ros::Subscriber subscriber_;
  Ogre::Overlay* overlay_ = nullptr;
  Ogre::OverlayContainer* panel_ = nullptr;
  Ogre::TextAreaOverlayElement* text_ = nullptr;
  std::string prefix_;
};
}  // namespace brs_experiment
