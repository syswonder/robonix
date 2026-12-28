// Inclusive polygon/ray intersection with a metric safety margin.
#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
namespace region_geometry {
struct Point { double x,y; };
inline double cross(Point a,Point b,Point c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
inline bool on(Point p,Point a,Point b){return std::abs(cross(a,b,p))<=1e-10&&p.x>=std::min(a.x,b.x)-1e-10&&p.x<=std::max(a.x,b.x)+1e-10&&p.y>=std::min(a.y,b.y)-1e-10&&p.y<=std::max(a.y,b.y)+1e-10;}
inline bool intersect(Point a,Point b,Point c,Point d){double x=cross(a,b,c),y=cross(a,b,d),z=cross(c,d,a),w=cross(c,d,b);return (((x>0&&y<0)||(x<0&&y>0))&&((z>0&&w<0)||(z<0&&w>0)))||on(c,a,b)||on(d,a,b)||on(a,c,d)||on(b,c,d);}
inline double distance(Point p,Point a,Point b){double dx=b.x-a.x,dy=b.y-a.y,n=dx*dx+dy*dy;double t=n?std::max(0.,std::min(1.,((p.x-a.x)*dx+(p.y-a.y)*dy)/n)):0.;return std::hypot(p.x-a.x-t*dx,p.y-a.y-t*dy);}
inline bool contains(const std::vector<Point>&v,Point p){bool in=false;for(size_t i=0,j=v.size()-1;i<v.size();j=i++){auto a=v[j],b=v[i];if(on(p,a,b))return true;if((a.y>p.y)!=(b.y>p.y)&&p.x<(b.x-a.x)*(p.y-a.y)/(b.y-a.y)+a.x)in=!in;}return in;}
inline bool hits(const std::vector<Point>&v,Point a,Point b,double margin){if(contains(v,a)||contains(v,b))return true;for(size_t i=0;i<v.size();++i){auto c=v[i],d=v[(i+1)%v.size()];if(intersect(a,b,c,d)||std::min({distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b)})<=margin+1e-10)return true;}return false;}
}
