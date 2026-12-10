
#include <cassert>
#include <cmath>
#include <algorithm>
#include <list>
#include "obstacle_detector/utilities/figure_fitting.h"
using namespace std;
using namespace obstacle_detector;
class ObstacleExtractor {
public:
 bool p_circles_from_visibles_=true, p_discard_converted_segments_=true;
 double p_min_circle_fit_curvature_=.010, p_max_circle_fit_residual_=.025;
 double p_radius_enlargement_=.05, p_max_circle_radius_=.45;
 int p_min_circle_fit_points_=6;
 list<Segment> segments_; list<Circle> circles_;
 void detectCircles();
};
void ObstacleExtractor::detectCircles() {
  for (auto segment = segments_.begin(); segment != segments_.end(); ++segment) {
    if (p_circles_from_visibles_) {
      bool segment_is_visible = true;
      for (const PointSet& ps : segment->point_sets) {
        if (!ps.is_visible) {
          segment_is_visible = false;
          break;
        }
      }
      if (!segment_is_visible)
        continue;
    }

    // A short, noisy straight wall can also produce a small fitted radius.
    // Require transverse point spread before converting it to a circle.
    // The default zero threshold preserves the upstream behavior.
    if (p_min_circle_fit_curvature_ > 0.0) {
      double count = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, syy = 0.0, sxy = 0.0;
      for (const PointSet& ps : segment->point_sets) {
        PointIterator point = ps.begin;
        for (int i = 0; i < ps.num_points; ++i, ++point) {
          const double x = point->x, y = point->y;
          count += 1.0; sx += x; sy += y; sxx += x*x; syy += y*y; sxy += x*y;
        }
      }
      if (count < 3.0) continue;
      const double xx = sxx/count - (sx/count)*(sx/count);
      const double yy = syy/count - (sy/count)*(sy/count);
      const double xy = sxy/count - (sx/count)*(sy/count);
      const double lambda_min = 0.5*(xx + yy - sqrt((xx-yy)*(xx-yy) + 4.0*xy*xy));
      if (sqrt(max(0.0, lambda_min)) < p_min_circle_fit_curvature_) continue;
    }

    Circle circle(*segment);
    if (p_max_circle_fit_residual_ > 0.0) {
      // The upstream segment-to-circle triangle is only a coarse hypothesis.
      // Validate the actual measured arc, retaining a segment on rejection.
      list<Point> points;
      for (const PointSet& ps : segment->point_sets) {
        PointIterator point = ps.begin;
        for (int i = 0; i < ps.num_points; ++i, ++point) points.push_back(*point);
      }
      // Four samples leave a residual degree of freedom for a 3-parameter fit.
      // The legacy six-point default is configurable for sparse scan arcs.
      if (points.size() < static_cast<size_t>(max(4, p_min_circle_fit_points_))) continue;
      Circle fitted = fitCircle(points);
      if (!isfinite(fitted.center.x) || !isfinite(fitted.center.y) ||
          !isfinite(fitted.radius) || fitted.radius <= 0.0) continue;
      double squared_error = 0.0;
      for (const Point& point : points) {
        const double error = (point-fitted.center).length()-fitted.radius;
        squared_error += error*error;
      }
      if (sqrt(squared_error/points.size()) > p_max_circle_fit_residual_) continue;
      fitted.point_sets = segment->point_sets;
      circle = fitted;
    }
    circle.radius += p_radius_enlargement_;

    if (circle.radius < p_max_circle_radius_) {
      circles_.push_back(circle);

      if (p_discard_converted_segments_) {
        segment = segments_.erase(segment);
        --segment;
      }
    }
  }
}


void add(ObstacleExtractor& e, list<Point>& points) {
 PointSet ps; ps.begin=points.begin(); ps.end=prev(points.end());
 ps.num_points=points.size(); ps.is_visible=true;
 e.segments_.push_back(fitSegment(ps));
}
int main() {
 list<Point> arc;
 const double noise[]={.002,-.004,.003,-.002,.001};
 for(int i=-2;i<=2;++i) {
  double phi=i*M_PI/180.,c=4.4;
  double r=c*cos(phi)-sqrt(.2*.2-c*c*sin(phi)*sin(phi))+noise[i+2];
  arc.emplace_back(r*cos(phi),r*sin(phi));
 }
 ObstacleExtractor legacy; add(legacy,arc);legacy.detectCircles();
 assert(legacy.circles_.empty() && legacy.segments_.size()==1);
 for (int threshold : {4,5}) {
  ObstacleExtractor sparse;sparse.p_min_circle_fit_points_=threshold;
  add(sparse,arc);sparse.detectCircles();
  assert(sparse.circles_.size()==1 && sparse.segments_.empty());
  assert(abs(sparse.circles_.front().radius-.25)<.04);
 }
 list<Point> wall;
 const double wall_noise[]={.01,-.008,.004,-.006,.009};
 for(int i=-2;i<=2;++i)wall.emplace_back(4.4+wall_noise[i+2],i*.08);
 ObstacleExtractor straight;straight.p_min_circle_fit_points_=4;
 add(straight,wall);straight.detectCircles();
 assert(straight.circles_.empty() && straight.segments_.size()==1);
 list<Point> three(arc.begin(),next(arc.begin(),3));
 ObstacleExtractor underdetermined;underdetermined.p_min_circle_fit_points_=0;
 add(underdetermined,three);underdetermined.detectCircles();
 assert(underdetermined.circles_.empty() && underdetermined.segments_.size()==1);
}
