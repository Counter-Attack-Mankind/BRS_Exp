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
  if (!overlay_) return;
  Ogre::OverlayManager& manager = Ogre::OverlayManager::getSingleton();
  overlay_->hide();
  if (panel_ && brs_text_) panel_->removeChild(brs_text_->getName());
  if (panel_ && ha_text_) panel_->removeChild(ha_text_->getName());
  if (brs_text_) manager.destroyOverlayElement(brs_text_);
  if (ha_text_) manager.destroyOverlayElement(ha_text_);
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
  panel_->setDimensions(180.0, 60.0);
  auto make_text = [&](const std::string& name, double y,
                       const Ogre::ColourValue& color,
                       const std::string& caption) {
    auto* text = static_cast<Ogre::TextAreaOverlayElement*>(
        manager.createOverlayElement("TextArea", prefix_ + name));
    text->setMetricsMode(Ogre::GMM_PIXELS);
    text->setPosition(0.0, y);
    text->setDimensions(180.0, 28.0);
    text->setParameter("font_name", "Liberation Sans");
    text->setParameter("char_height", "22");
    text->setColour(color);
    text->setCaption(caption);
    panel_->addChild(text);
    return text;
  };
  brs_text_ = make_text("BRS", 0.0,
      Ogre::ColourValue(0x17 / 255.0f, 0x64 / 255.0f, 0xa0 / 255.0f),
      "BRS");
  ha_text_ = make_text("HA", 27.0,
      Ogre::ColourValue(0xb5 / 255.0f, 0x3b / 255.0f, 0x39 / 255.0f),
      "HA");
  overlay_->add2D(panel_);
}

void PlannerOverlayDisplay::onEnable() {
  if (overlay_) overlay_->show();
}
void PlannerOverlayDisplay::onDisable() {
  if (overlay_) overlay_->hide();
}
}  // namespace brs_experiment

PLUGINLIB_EXPORT_CLASS(brs_experiment::PlannerOverlayDisplay, rviz::Display)
