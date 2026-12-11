#include "visualize/footprint_visualizer.h"

#include <vector>

#include "common/util/color.h"
#include "visualize/visualization_palette.h"
#include "visualize/visualization_plot.h"

namespace visualization {

void FootprintVisualizer::Update(
    const optimizer::FootprintInterval& interval,
    std::size_t interval_index, bool force) {
  if (!force && interval_index == last_interval_) return;
  last_interval_ = interval_index;

  std::vector<double> x;
  std::vector<double> y;
  x.reserve(interval.corners.size());
  y.reserve(interval.corners.size());
  double center_x = 0.0;
  double center_y = 0.0;
  for (const auto& corner : interval.corners) {
    x.push_back(corner.x());
    y.push_back(corner.y());
    center_x += corner.x();
    center_y += corner.y();
  }
  center_x /= static_cast<double>(interval.corners.size());
  center_y /= static_cast<double>(interval.corners.size());

  Color outline = interval.gear ? palette::PlannerForward(planner_)
                                : palette::PlannerReverse(planner_);
  Color fill = palette::WithAlpha(outline, palette::kFootprintFillAlpha);
  VisualizationPlot::PlotFilledPolygon(
      x, y, fill, 0, namespace_prefix_ + "_footprint_fill", 0.022);
  VisualizationPlot::PlotPolygon(
      x, y, 0.012, outline, 0, namespace_prefix_ + "_footprint_outline");

  (void)center_x;
  (void)center_y;
}

void FootprintVisualizer::Clear() {
  VisualizationPlot::ClearMarkers(namespace_prefix_ + "_footprint_fill", 0, 0);
  VisualizationPlot::ClearMarkers(namespace_prefix_ + "_footprint_outline", 0, 0);
  last_interval_ = static_cast<std::size_t>(-1);
}

}  // namespace visualization
