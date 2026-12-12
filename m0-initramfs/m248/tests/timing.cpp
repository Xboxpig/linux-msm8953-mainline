#include <dlfcn.h>
// Camera2 NDK test: aggregate statistics only. Never write pixel buffers.
#include <camera/NdkCameraManager.h>
#include <media/NdkImageReader.h>
#include <android/native_window.h>
#include <unistd.h>
#include <time.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <atomic>
#include <algorithm>
#define TRY(c) do {int rc=(c); if(rc){fprintf(stderr,"%s: %d\n",#c,rc); return 1;}}while(0)
static std::atomic<int> frames{0};
static std::atomic<int> ae{0}, af{0}, expus{0};
static void complete(void*, ACameraCaptureSession*, ACaptureRequest*, const ACameraMetadata* m){
 ACameraMetadata_const_entry e{};
 if(!ACameraMetadata_getConstEntry(m,ACAMERA_SENSOR_EXPOSURE_TIME,&e)) expus=e.data.i64[0]/1000;
 if(!ACameraMetadata_getConstEntry(m,ACAMERA_CONTROL_AE_STATE,&e)) ae=e.data.u8[0];
 if(!ACameraMetadata_getConstEntry(m,ACAMERA_CONTROL_AF_STATE,&e)) af=e.data.u8[0];
}
static void image(void*, AImageReader* reader){
 AImage* im=nullptr;
 if(AImageReader_acquireLatestImage(reader,&im)||!im)return;
 int frame=++frames;
 int64_t sensor=0; AImage_getTimestamp(im,&sensor);
 timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
 int64_t now=int64_t(t.tv_sec)*1000000000+t.tv_nsec;
 static int64_t prev=0,prevS=0,first=0,maxGap=0,maxSensor=0;
 static int stalls=0;
 if(!first)first=now;
 if(frame>1){
     auto gap=now-prev, dg=sensor-prevS;
     if(gap>120000000 || dg>120000000){
        printf("gap n=%d at=%.3f delivered=%.1f sensor=%.1f lag=%.1f AF=%d\n",frame,now/1e9,gap/1e6,dg/1e6,(now-sensor)/1e6,af.load());stalls++;
     }
     maxGap=std::max(maxGap,gap);maxSensor=std::max(maxSensor,dg);
 }
 if(frame%30==0)printf("timing n=%d fps=%.1f maxGap=%.1f maxSensor=%.1f stalls=%d\n",frame,(frame-1)*1e9/(now-first),maxGap/1e6,maxSensor/1e6,stalls);
 prev=now;prevS=sensor;
 if(frame%30==0 || frame==1){
  int32_t w,h,s[3],p[3]; uint8_t* b[3]; int len[3];
  AImage_getWidth(im,&w); AImage_getHeight(im,&h);
  for(int i=0;i<3;i++){AImage_getPlaneRowStride(im,i,&s[i]); AImage_getPlanePixelStride(im,i,&p[i]); AImage_getPlaneData(im,i,&b[i],&len[i]);}
  double l=0,u=0,v=0,white=0,black=0,sat=0,edge=0,n=0,ne=0; int hist[256]={};
  for(int y=4;y<h-4;y+=4)for(int x=4;x<w-4;x+=4){
   auto z=b[0]+y*s[0]+x*p[0]; int Y=*z; l+=Y;hist[Y]++;
   int U=b[1][(y/2)*s[1]+(x/2)*p[1]]-128,V=b[2][(y/2)*s[2]+(x/2)*p[2]]-128;
   u+=U;v+=V;white+=(Y>=232);black+=(Y<=20);sat+=std::sqrt(float(U*U+V*V));n++;
   if(x>w/4&&x<3*w/4&&y>h/4&&y<3*h/4){
     edge+=abs(2*Y-z[-p[0]]-z[p[0]])+abs(2*Y-z[-s[0]]-z[s[0]]);ne++;
   }
  }
  auto pct=[&](double q){int sum=0;for(int i=0;i<256;i++){sum+=hist[i];if(sum>=q*n)return i;}return 255;};
  printf("n=%d Y=%.1f p05/50/95=%d/%d/%d white=%.2f%% dark=%.2f%% UV=%+.1f/%+.1f C=%.1f edge=%.2f AE=%d exp_us=%d AF=%d\n",frame,l/n,pct(.05),pct(.5),pct(.95),white*100/n,black*100/n,u/n,v/n,sat/n,edge/ne,ae.load(),expus.load(),af.load());
 }
 AImage_delete(im);
}
int main(int argc,char** argv){
 setbuf(stdout,nullptr);
 void *binder=dlopen("libbinder_ndk.so",RTLD_NOW); auto start=(void(*)())dlsym(binder,"ABinderProcess_startThreadPool"); if(!start)return 4; start();
 if(argc<2)return 1;
 int count=argc>2?atoi(argv[2]):90; int w=argc>3?atoi(argv[3]):640,h=w*3/4;
 ACameraManager* mgr=ACameraManager_create();
 ACameraMetadata* md=nullptr;
 TRY(ACameraManager_getCameraCharacteristics(mgr,argv[1],&md));
 ACameraMetadata_const_entry e{};
 TRY(ACameraMetadata_getConstEntry(md,ACAMERA_SENSOR_ORIENTATION,&e));
 printf("id=%s orientation=%d\n",argv[1],e.data.i32[0]);
 TRY(ACameraMetadata_getConstEntry(md,ACAMERA_CONTROL_AF_AVAILABLE_MODES,&e));
 printf("af modes:");for(unsigned i=0;i<e.count;i++)printf(" %d",e.data.u8[i]);puts("");
 ACameraMetadata_free(md);
 ACameraDevice* dev=nullptr;
 ACameraDevice_stateCallbacks cb{nullptr,[](void*,ACameraDevice*){puts("disconnected");},[](void*,ACameraDevice*,int c){printf("camera error=%d\n",c);}};
 TRY(ACameraManager_openCamera(mgr,argv[1],&cb,&dev));
 AImageReader* reader=nullptr; ANativeWindow* win=nullptr;
 TRY(AImageReader_new(w,h,AIMAGE_FORMAT_YUV_420_888,5,&reader));
 AImageReader_ImageListener listener{nullptr,image};
 TRY(AImageReader_setImageListener(reader,&listener));
 TRY(AImageReader_getWindow(reader,&win));
 ACaptureSessionOutputContainer* outputs=nullptr;ACaptureSessionOutput* out=nullptr;
 TRY(ACaptureSessionOutputContainer_create(&outputs)); TRY(ACaptureSessionOutput_create(win,&out)); TRY(ACaptureSessionOutputContainer_add(outputs,out));
 ACameraCaptureSession* sess=nullptr;
 auto noop=[](void*,ACameraCaptureSession*){};
 ACameraCaptureSession_stateCallbacks events{nullptr,noop,noop,noop};
 TRY(ACameraDevice_createCaptureSession(dev,outputs,&events,&sess));
 ACaptureRequest* req=nullptr;ACameraOutputTarget* tgt=nullptr;
 TRY(ACameraDevice_createCaptureRequest(dev,TEMPLATE_PREVIEW,&req));
 TRY(ACameraOutputTarget_create(win,&tgt));TRY(ACaptureRequest_addTarget(req,tgt));
 ACameraCaptureSession_captureCallbacks cc{};cc.onCaptureCompleted=complete;
 if(argc>4){uint8_t mode=atoi(argv[4]); TRY(ACaptureRequest_setEntry_u8(req,ACAMERA_CONTROL_AF_MODE,1,&mode));}
 TRY(ACameraCaptureSession_setRepeatingRequest(sess,&cc,1,&req,nullptr));
 for(int t=0;t<320&&frames<count;t++)usleep(50000);
 ACameraCaptureSession_stopRepeating(sess);
 ACameraCaptureSession_close(sess);ACameraDevice_close(dev); AImageReader_delete(reader);
 ACaptureRequest_free(req); ACameraOutputTarget_free(tgt); ACaptureSessionOutput_free(out); ACaptureSessionOutputContainer_free(outputs);
 ACameraManager_delete(mgr);
 printf("total %d\n",frames.load());return frames>=count?0:2;
}
