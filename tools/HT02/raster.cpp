// Orthographic triangle rasterizer. Pixel centre (0.5,0.5). Depth grows toward the eye.
#include <algorithm>
#include <cmath>
#include <cstdint>
using namespace std;
struct V{float x,y,z,a,b,c;};
extern "C" void raster(int w,int h,const V*vs,const int*fs,int count,int part,float* Z,unsigned char* ID,float* normals){
 for(int f=0;f<count;++f){
  V a=vs[fs[f*3]],b=vs[fs[f*3+1]],c=vs[fs[f*3+2]];
  int l=max(0,(int)floor(min({a.x,b.x,c.x}))), r=min(w-1,(int)ceil(max({a.x,b.x,c.x})));
  int u=max(0,(int)floor(min({a.y,b.y,c.y}))), d=min(h-1,(int)ceil(max({a.y,b.y,c.y})));
  double x1=b.x-a.x,y1=b.y-a.y,x2=c.x-a.x,y2=c.y-a.y,den=x1*y2-x2*y1;
  if(fabs(den)<1e-11)continue;
  for(int j=u;j<=d;j++)for(int i=l;i<=r;i++){
   double x=i+.5-a.x,y=j+.5-a.y;float B=(x*y2-y*x2)/den,C=(x1*y-y1*x)/den,A=1-B-C;
   if(A<-.000001||B<-.000001||C<-.000001)continue;
   float z=A*a.z+B*b.z+C*c.z;
   int k=i+j*w;
   if(z<=Z[k])continue;
   ID[k]=part;Z[k]=z;
   float* N=normals+k*3;
   N[0]=A*a.a+B*b.a+C*c.a;N[1]=A*a.b+B*b.b+C*c.b;N[2]=A*a.c+B*b.c+C*c.c;
  }
 }
}
float sat(float a){return max(0.f,min(a,1.f));}
extern "C" void light(int w,int h,const float*Z,const unsigned char*ID,const float*norm,const float*colors,unsigned char*out){
 for(int j=0;j<h;j++)for(int i=0;i<w;i++){
  int k=j*w+i,t=k*3;int m=ID[k];if(!m)continue;
  const float* color=colors+5*m;const float* N=norm+t;
  float length=sqrtf(N[0]*N[0]+N[1]*N[1]+N[2]*N[2])+1.e-8f;
  float x=N[0]/length,y=N[1]/length,z=fabs(N[2])/length;
  float ao=0.f;
  for(int rad=2;rad<80;rad*=3)
  for(int a=-1;a<=1;a++)for(int b=-1;b<=1;b++){
   if(!a&&!b)continue;
   int u=i+a*rad,v=j+b*rad;
   if(u<0||v<0||u>=w||v>=h)continue;
   int n=u+v*w;if(!ID[n])continue;
   float dz=(Z[n]-Z[k])/rad;
   float d2=a*a+b*b+dz*dz;
   ao+=sat((x*a-y*b+z*dz)/sqrtf(d2)-.045f)*min(1.f,30.f/d2);
  }
  float visibility=1.f-.041f*ao;
  float metal=color[3],wood=color[4];
  float key=sat(-x*.45f+y*.65f+z*.61f),fill=sat(.54f*x+.18f*y+.3f*z);
  float refl=2*y*z-.3f*x*z;
  float bands=.11f*cosf(11*refl+1.2f)+.08f*cosf(5*refl);
  float diff=.44f+.49f*key+.24f*fill+.07f*z+metal*(bands-.078f);
  float shine=powf(sat(-.28f*x+.37f*y+.886f*z),22.f)*(.1f+.39f*metal)+(.16f+.22f*metal)*powf(1-z,3);
  if(wood>0){float g=i*.326f-j*.945f;diff+=.021f*sinf(.52f*g+2*sinf(.017f*i+.02f*g))+.012f*cosf(g*.227f);}
  for(int c=0;c<3;c++)out[t+c]=clamp(visibility*(color[c]*diff+shine*186.f)+c*1.9f,0.f,255.f);
 }
}
