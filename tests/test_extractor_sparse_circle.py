"""Exercise the actual detector admission routine on sparse arcs and walls."""
from pathlib import Path
import shutil
import subprocess
import pytest


def test_sparse_arc_fit_retains_wall_rejection_and_legacy_default(tmp_path):
    source=Path(__file__).resolve().parents[1]/'runtime_ros/src/obstacle_detector'
    if not (source/'src/obstacle_extractor.cpp').exists() or shutil.which('g++') is None:
        pytest.skip('requires the local patched extractor checkout and g++')
    text=(source/'src/obstacle_extractor.cpp').read_text()
    routine=text[text.index('void ObstacleExtractor::detectCircles()'):text.index('void ObstacleExtractor::mergeCircles()')]
    code=r'''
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
'''+routine+r'''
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
'''
    cpp=tmp_path/'sparse.cpp';cpp.write_text(code);binary=tmp_path/'sparse'
    subprocess.run(['g++','-std=c++17','-I'+str(source/'include'),str(cpp),'-larmadillo','-o',str(binary)],check=True,capture_output=True)
    subprocess.run([str(binary)],check=True,capture_output=True)
