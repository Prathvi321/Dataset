#include <algorithm>
#include <cmath>
using namespace std;
extern "C" void draw(const double* data,const int* faces,int n,int label,int w,int h,unsigned char* indexmap,double* zmap){
for(int k=0;k<n;k++){
 const double *a=data+faces[3*k]*3,*b=data+faces[3*k+1]*3,*c=data+faces[3*k+2]*3;
 const double ax=a[0]-.5,ay=a[1]-.5,bx=b[0]-a[0],by=b[1]-a[1],cx=c[0]-a[0],cy=c[1]-a[1];
 const double det=bx*cy-by*cx;
 if(fabs(det)<1e-13)continue;
 int x0=max(0,int(ceil(ax+min({0.,bx,cx})))),x1=min(w-1,int(floor(ax+max({0.,bx,cx}))));
 int y0=max(0,int(ceil(ay+min({0.,by,cy})))),y1=min(h-1,int(floor(ay+max({0.,by,cy}))));
 for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
  double s=((x-ax)*cy-(y-ay)*cx)/det,t=((y-ay)*bx-(x-ax)*by)/det;
  if(s< -1e-9 || t< -1e-9 || s+t>1.000000001)continue;
  double z=a[2]+s*(b[2]-a[2])+t*(c[2]-a[2]);
  if(z<zmap[w*y+x]){zmap[w*y+x]=z;indexmap[w*y+x]=label;}
 }
}
}
