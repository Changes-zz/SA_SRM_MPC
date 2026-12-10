#include <cassert>
#include <cmath>
#include <algorithm>
#include "obstacle_detector/utilities/circle.h"
using namespace std;
using namespace obstacle_detector;
class ObstacleExtractor {
 public:
  double p_max_circle_fit_residual_=0.012, p_max_circle_radius_=0.45;
  bool compareCircles(const Circle&,const Circle&,Circle&);
};
bool ObstacleExtractor::compareCircles(const Circle& c1, const Circle& c2, Circle& merged_circle) {
  if (&c1 == &c2)
    return false;

  // If circle c1 is fully inside c2 - merge and leave as c2
  if (c2.radius - c1.radius >= (c2.center - c1.center).length()) {
    merged_circle = c2;
    return true;
  }

  // If circle c2 is fully inside c1 - merge and leave as c1
  if (c1.radius - c2.radius >= (c2.center - c1.center).length()) {
    merged_circle = c1;
    return true;
  }

  // Near-identical arc hypotheses need one enclosing disc. The upstream
  // overlap formula adds a radius twice and can reject duplicates merely
  // because that inflated result exceeds max_circle_radius.
  const double separation = (c2.center-c1.center).length();
  if (p_max_circle_fit_residual_ > 0.0 && separation > 0.0 &&
      separation < 0.5*min(c1.radius,c2.radius)) {
    const double radius = 0.5*(separation+c1.radius+c2.radius);
    if (radius < p_max_circle_radius_) {
      merged_circle = Circle(c1.center+(c2.center-c1.center)*((radius-c1.radius)/separation),radius);
      merged_circle.point_sets = c1.point_sets;
      merged_circle.point_sets.insert(merged_circle.point_sets.end(),c2.point_sets.begin(),c2.point_sets.end());
      return true;
    }
  }

  // If circles intersect and are 'small' - merge
  if (c1.radius + c2.radius >= separation) {
    Point center = c1.center + (c2.center - c1.center) * c1.radius / (c1.radius + c2.radius);
    double radius = (c1.center - center).length() + c1.radius;

    Circle circle(center, radius);
    circle.radius += max(c1.radius, c2.radius);

    if (circle.radius < p_max_circle_radius_) {
      circle.point_sets.insert(circle.point_sets.end(), c1.point_sets.begin(), c1.point_sets.end());
      circle.point_sets.insert(circle.point_sets.end(), c2.point_sets.begin(), c2.point_sets.end());
      merged_circle = circle;
      return true;
    }
  }

  return false;
}

int main() {
 ObstacleExtractor extractor;
 Circle a(Point(0.,0.),.246), b(Point(.005,.002),.247), merged;
 assert(extractor.compareCircles(a,b,merged));
 assert(merged.radius < .251);
 assert((merged.center-a.center).length()+a.radius<=merged.radius+1e-12);
 assert((merged.center-b.center).length()+b.radius<=merged.radius+1e-12);
 Circle separate(Point(.45,0.),.25);
 assert(!extractor.compareCircles(a,separate,merged));
 Circle identical(Point(0.,0.),.246);
 assert(extractor.compareCircles(a,identical,merged));
 assert(isfinite(merged.radius) && abs(merged.radius-.246)<1e-12);
}
