#include "region_geometry.h"
#include <stdexcept>
using namespace region_geometry;
void check(bool v){if(!v)throw std::runtime_error("polygon geometry assertion failed");}
int main(){
 std::vector<Point> p={{0,0},{3,0},{3,1},{1,1},{1,3},{0,3}};
 check(hits(p,{-1,.5},{4,.5},0));
 check(!hits(p,{1.5,2},{2.8,2},0)); // inside bounding box, outside concave polygon
 check(hits(p,{.5,.5},{.7,.5},0)); // both ends inside
 check(hits(p,{-1,0},{0,0},0)); // boundary contact
 check(!hits(p,{1.04,2},{2,2},.03));
 check(hits(p,{1.04,2},{2,2},.05)); // metric margin
 check(hits(p,{1,1},{1,1},0));
 check(!hits(p,{2,2},{2,2},0));
 return 0;
}
