"""Compile the actual patched merge routine without ROS transport dependencies."""
from pathlib import Path
import shutil
import subprocess
import pytest


def test_patched_extractor_merges_duplicate_arcs_with_an_enclosing_disc(tmp_path):
    source=Path(__file__).resolve().parents[1]/'runtime_ros/src/obstacle_detector'
    if not (source/'src/obstacle_extractor.cpp').exists() or shutil.which('g++') is None:
        pytest.skip('requires the local patched extractor checkout and g++')
    text=(source/'src/obstacle_extractor.cpp').read_text()
    begin=text.index('bool ObstacleExtractor::compareCircles(')
    end=text.index('\nvoid ObstacleExtractor::publishVisualizationObstacles',begin)
    routine=text[begin:end]
    code='''#include <cassert>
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
'''+routine+'''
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
'''
    cpp=tmp_path/'merge.cpp';cpp.write_text(code);binary=tmp_path/'merge'
    subprocess.run(['g++','-std=c++17','-I'+str(source/'include'),str(cpp),'-o',str(binary)],check=True,capture_output=True)
    subprocess.run([str(binary)],check=True,capture_output=True)
