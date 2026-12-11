#include "visualize/planner_overlay_display.h"

#include <OgreColourValue.h>
#include <OgreOverlay.h>
#include <OgreOverlayContainer.h>
#include <OgreOverlayManager.h>
#include <OgreTextAreaOverlayElement.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz/display_context.h>

#include <cstdint>

namespace brs_experiment {
PlannerOverlayDisplay::~PlannerOverlayDisplay() {
  subscriber_.shutdown();
  if (!overlay_) return;
  Ogre::OverlayManager& manager = Ogre::OverlayManager::getSingleton();
  overlay_->hide();
  if (panel_ && text_) panel_->removeChild(text_->getName());
  if (text_) manager.destroyOverlayElement(text_);
  if (panel_) manager.destroyOverlayElement(panel_);
  manager.destroy(overlay_);
}

void PlannerOverlayDisplay::onInitialize() {
  rviz::Display::onInitialize();
  prefix_ = "BRSExperimentPlanner_" +
            std::to_string(reinterpret_cast<std::uintptr_t>(this));
  Ogre::OverlayManager& manager = Ogre::OverlayManager::getSingleton();
  overlay_ = manager.create(prefix_ + "Overlay");
  panel_ = static_cast<Ogre::OverlayContainer*>(
      manager.createOverlayElement("Panel", prefix_ + "Panel"));
  panel_->setMetricsMode(Ogre::GMM_PIXELS);
  panel_->setPosition(12.0, 12.0);
  panel_->setDimensions(260.0, 42.0);
  text_ = static_cast<Ogre::TextAreaOverlayElement*>(
      manager.createOverlayElement("TextArea", prefix_ + "Text"));
  text_->setMetricsMode(Ogre::GMM_PIXELS);
  text_->setPosition(0.0, 0.0);
  text_->setDimensions(260.0, 42.0);
  text_->setParameter("font_name", "Liberation Sans");
  text_->setParameter("char_height", "24");
  text_->setColour(Ogre::ColourValue::White);
  text_->setCaption("Planner: BRS");
  panel_->addChild(text_);
  overlay_->add2D(panel_);
}

void PlannerOverlayDisplay::onEnable() {
  subscriber_ = update_nh_.subscribe("/simulation/planner", 1,
                                     &PlannerOverlayDisplay::Callback, this);
  if (overlay_) overlay_->show();
}
void PlannerOverlayDisplay::onDisable() {
  subscriber_.shutdown();
  if (overlay_) overlay_->hide();
}
void PlannerOverlayDisplay::Callback(const std_msgs::String::ConstPtr& message) {
  if (text_) text_->setCaption("Planner: " + message->data);
  if (context_) context_->queueRender();
}
}  // namespace brs_experiment

PLUGINLIB_EXPORT_CLASS(brs_experiment::PlannerOverlayDisplay, rviz::Display)
