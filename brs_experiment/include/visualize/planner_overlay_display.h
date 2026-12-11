#pragma once

#include <rviz/display.h>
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
  Ogre::Overlay* overlay_ = nullptr;
  Ogre::OverlayContainer* panel_ = nullptr;
  Ogre::TextAreaOverlayElement* brs_text_ = nullptr;
  Ogre::TextAreaOverlayElement* ha_text_ = nullptr;
  std::string prefix_;
};
}  // namespace brs_experiment
