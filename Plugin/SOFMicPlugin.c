// SOFMic HAL plug-in: presents the SOF DMIC capture of SOFMic.kext as a CoreAudio input device.
// The kext maps its capture DMA ring (64 KB, 4096 frames of 4 x int32 at 48 kHz) read-only into
// this process and reports the DMA position; zero time stamps are derived from that position so
// the device clock follows the hardware.
#include <CoreAudio/AudioServerPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <mach/mach_time.h>
#include <pthread.h>
#include <os/log.h>
#include <string.h>
#include <stdatomic.h>
#include <math.h>
#include <unistd.h>

enum { kObjPlugIn=kAudioObjectPlugInObject, kObjDevice=2, kObjStream=3, kObjVolume=4 };
#define kDeviceUID "SOFMic_DMIC_UID"
#define kModelUID "SOFMic_DMIC_Model"
static const Float64 kRate=48000.0;
static const UInt32 kRingFrames=4096, kHwChannels=4, kChannels=2;
static const UInt32 kSafetyOffset=256, kLatency=48;

static AudioServerPlugInHostRef gHost;
static pthread_mutex_t gMutex=PTHREAD_MUTEX_INITIALIZER;
static UInt32 gRefCount=0, gIOCount=0;
static io_connect_t gConn=IO_OBJECT_NULL;
static const int32_t *gRing=NULL;
static mach_vm_address_t gRingAddr=0;
static mach_vm_size_t gRingSize=0;
static Float64 gTicksPerFrame=0;
static Float32 gVolumeDB=6.0f, gGain=1.9952623f;  // input gain control, 0..+24 dB
static os_log_t gLog;

#define LOG(...) os_log(gLog,__VA_ARGS__)

// ---- kext connection ----
static OSStatus openKext(void) {
	if (gConn) return 0;
	io_service_t svc=IOServiceGetMatchingService(kIOMainPortDefault,IOServiceMatching("SOFMic"));
	if (!svc) {LOG("SOFMic service not found");return kAudioHardwareNotRunningError;}
	kern_return_t kr=IOServiceOpen(svc,mach_task_self(),0,&gConn);
	IOObjectRelease(svc);
	if (kr) {LOG("IOServiceOpen failed 0x%x",kr);gConn=IO_OBJECT_NULL;return kAudioHardwareIllegalOperationError;}
	kr=IOConnectMapMemory64(gConn,0,mach_task_self(),&gRingAddr,&gRingSize,kIOMapAnywhere);
	if (kr || gRingSize<kRingFrames*kHwChannels*4) {
		LOG("map failed 0x%x size %llu",kr,gRingSize);IOServiceClose(gConn);gConn=IO_OBJECT_NULL;return kAudioHardwareIllegalOperationError;
	}
	gRing=(const int32_t *)(uintptr_t)gRingAddr;
	return 0;
}

static bool position(UInt64 *frames,UInt64 *host) {
	uint64_t out[3]={0};uint32_t n=3;
	if (!gConn || IOConnectCallScalarMethod(gConn,2,NULL,0,out,&n) || n<3 || !out[2]) return false;
	*frames=out[0];*host=out[1];
	return true;
}

// ---- IUnknown / plug-in interface ----
static HRESULT QueryInterface(void *,REFIID,LPVOID *);
static ULONG AddRef(void *);
static ULONG Release(void *);
static OSStatus Initialize(AudioServerPlugInDriverRef,AudioServerPlugInHostRef);
static OSStatus CreateDevice(AudioServerPlugInDriverRef,CFDictionaryRef,const AudioServerPlugInClientInfo *,AudioObjectID *) {return kAudioHardwareUnsupportedOperationError;}
static OSStatus DestroyDevice(AudioServerPlugInDriverRef,AudioObjectID) {return kAudioHardwareUnsupportedOperationError;}
static OSStatus AddDeviceClient(AudioServerPlugInDriverRef,AudioObjectID,const AudioServerPlugInClientInfo *) {return 0;}
static OSStatus RemoveDeviceClient(AudioServerPlugInDriverRef,AudioObjectID,const AudioServerPlugInClientInfo *) {return 0;}
static OSStatus PerformConfigChange(AudioServerPlugInDriverRef,AudioObjectID,UInt64,void *) {return 0;}
static OSStatus AbortConfigChange(AudioServerPlugInDriverRef,AudioObjectID,UInt64,void *) {return 0;}
static Boolean HasProperty(AudioServerPlugInDriverRef,AudioObjectID,pid_t,const AudioObjectPropertyAddress *);
static OSStatus IsPropertySettable(AudioServerPlugInDriverRef,AudioObjectID,pid_t,const AudioObjectPropertyAddress *,Boolean *);
static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef,AudioObjectID,pid_t,const AudioObjectPropertyAddress *,UInt32,const void *,UInt32 *);
static OSStatus GetPropertyData(AudioServerPlugInDriverRef,AudioObjectID,pid_t,const AudioObjectPropertyAddress *,UInt32,const void *,UInt32,UInt32 *,void *);
static OSStatus SetPropertyData(AudioServerPlugInDriverRef,AudioObjectID,pid_t,const AudioObjectPropertyAddress *,UInt32,const void *,UInt32,const void *);
static OSStatus StartIO(AudioServerPlugInDriverRef,AudioObjectID,UInt32);
static OSStatus StopIO(AudioServerPlugInDriverRef,AudioObjectID,UInt32);
static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef,AudioObjectID,UInt32,Float64 *,UInt64 *,UInt64 *);
static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef,AudioObjectID,UInt32,UInt32,Boolean *,Boolean *);
static OSStatus BeginIOOperation(AudioServerPlugInDriverRef,AudioObjectID,UInt32,UInt32,UInt32,const AudioServerPlugInIOCycleInfo *) {return 0;}
static OSStatus DoIOOperation(AudioServerPlugInDriverRef,AudioObjectID,AudioObjectID,UInt32,UInt32,UInt32,const AudioServerPlugInIOCycleInfo *,void *,void *);
static OSStatus EndIOOperation(AudioServerPlugInDriverRef,AudioObjectID,UInt32,UInt32,UInt32,const AudioServerPlugInIOCycleInfo *) {return 0;}

static AudioServerPlugInDriverInterface gInterface={
	NULL,QueryInterface,AddRef,Release,Initialize,CreateDevice,DestroyDevice,AddDeviceClient,RemoveDeviceClient,
	PerformConfigChange,AbortConfigChange,HasProperty,IsPropertySettable,GetPropertyDataSize,GetPropertyData,
	SetPropertyData,StartIO,StopIO,GetZeroTimeStamp,WillDoIOOperation,BeginIOOperation,DoIOOperation,EndIOOperation};
static AudioServerPlugInDriverInterface *gInterfacePtr=&gInterface;
static AudioServerPlugInDriverRef gDriver=&gInterfacePtr;

void *SOFMic_Create(CFAllocatorRef,CFUUIDRef type) {
	if (!CFEqual(type,kAudioServerPlugInTypeUUID)) return NULL;
	return gDriver;
}

static HRESULT QueryInterface(void *drv,REFIID iid,LPVOID *out) {
	CFUUIDRef req=CFUUIDCreateFromUUIDBytes(NULL,iid);
	HRESULT r=E_NOINTERFACE;
	if (CFEqual(req,IUnknownUUID) || CFEqual(req,kAudioServerPlugInDriverInterfaceUUID)) {
		pthread_mutex_lock(&gMutex);++gRefCount;pthread_mutex_unlock(&gMutex);
		*out=gDriver;r=S_OK;
	}
	CFRelease(req);
	return r;
}
static ULONG AddRef(void *) {pthread_mutex_lock(&gMutex);ULONG r=++gRefCount;pthread_mutex_unlock(&gMutex);return r;}
static ULONG Release(void *) {pthread_mutex_lock(&gMutex);ULONG r=gRefCount?--gRefCount:0;pthread_mutex_unlock(&gMutex);return r;}

static OSStatus Initialize(AudioServerPlugInDriverRef,AudioServerPlugInHostRef host) {
	gHost=host;
	gLog=os_log_create("org.sofmic.plugin","driver");
	mach_timebase_info_data_t tb;mach_timebase_info(&tb);
	gTicksPerFrame=(1e9/kRate)*tb.denom/tb.numer;
	LOG("initialized");
	return 0;
}

// ---- properties ----
static AudioStreamBasicDescription format(void) {
	AudioStreamBasicDescription f={0};
	f.mSampleRate=kRate;f.mFormatID=kAudioFormatLinearPCM;
	f.mFormatFlags=kAudioFormatFlagIsFloat|kAudioFormatFlagsNativeEndian|kAudioFormatFlagIsPacked;
	f.mBytesPerPacket=f.mBytesPerFrame=4*kChannels;f.mFramesPerPacket=1;f.mChannelsPerFrame=kChannels;f.mBitsPerChannel=32;
	return f;
}

static Boolean HasProperty(AudioServerPlugInDriverRef d,AudioObjectID obj,pid_t pid,const AudioObjectPropertyAddress *a) {
	UInt32 size=0;
	return GetPropertyDataSize(d,obj,pid,a,0,NULL,&size)==0;
}

static OSStatus IsPropertySettable(AudioServerPlugInDriverRef d,AudioObjectID obj,pid_t pid,const AudioObjectPropertyAddress *a,Boolean *out) {
	if (!HasProperty(d,obj,pid,a)) return kAudioHardwareUnknownPropertyError;
	*out=(obj==kObjVolume && (a->mSelector==kAudioLevelControlPropertyScalarValue || a->mSelector==kAudioLevelControlPropertyDecibelValue)) ||
		(obj==kObjDevice && a->mSelector==kAudioDevicePropertyNominalSampleRate) ||
		(obj==kObjStream && (a->mSelector==kAudioStreamPropertyVirtualFormat || a->mSelector==kAudioStreamPropertyPhysicalFormat));
	return 0;
}

#define OUT(type,val) do { if (inSize<sizeof(type)) return kAudioHardwareBadPropertySizeError; *(type *)out=(val); *outSize=sizeof(type); return 0; } while (0)

static OSStatus GetPropertyData(AudioServerPlugInDriverRef,AudioObjectID obj,pid_t,const AudioObjectPropertyAddress *a,
		UInt32 qSize,const void *qData,UInt32 inSize,UInt32 *outSize,void *out) {
	const bool input=a->mScope==kAudioObjectPropertyScopeInput || a->mScope==kAudioObjectPropertyScopeGlobal;
	switch (obj) {
	case kObjPlugIn:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: OUT(AudioClassID,kAudioObjectClassID);
		case kAudioObjectPropertyClass: OUT(AudioClassID,kAudioPlugInClassID);
		case kAudioObjectPropertyOwner: OUT(AudioObjectID,kAudioObjectUnknown);
		case kAudioObjectPropertyManufacturer: OUT(CFStringRef,CFSTR("SOFMic"));
		case kAudioObjectPropertyOwnedObjects:
		case kAudioPlugInPropertyDeviceList: if (inSize<4) {*outSize=0;return 0;} OUT(AudioObjectID,kObjDevice);
		case kAudioPlugInPropertyTranslateUIDToDevice: {
			CFStringRef uid=(qData && qSize==sizeof(CFStringRef))?*(CFStringRef *)qData:NULL;
			OUT(AudioObjectID,(uid && CFStringCompare(uid,CFSTR(kDeviceUID),0)==kCFCompareEqualTo)?kObjDevice:kAudioObjectUnknown);
		}
		case kAudioPlugInPropertyResourceBundle: OUT(CFStringRef,CFSTR(""));
		}
		break;
	case kObjDevice:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: OUT(AudioClassID,kAudioObjectClassID);
		case kAudioObjectPropertyClass: OUT(AudioClassID,kAudioDeviceClassID);
		case kAudioObjectPropertyOwner: OUT(AudioObjectID,kObjPlugIn);
		case kAudioObjectPropertyName: OUT(CFStringRef,CFSTR("Internal Microphone (DMIC)"));
		case kAudioObjectPropertyManufacturer: OUT(CFStringRef,CFSTR("SOFMic"));
		case kAudioDevicePropertyDeviceUID: OUT(CFStringRef,CFSTR(kDeviceUID));
		case kAudioDevicePropertyModelUID: OUT(CFStringRef,CFSTR(kModelUID));
		case kAudioDevicePropertyTransportType: OUT(UInt32,kAudioDeviceTransportTypeBuiltIn);
		case kAudioDevicePropertyRelatedDevices: OUT(AudioObjectID,kObjDevice);
		case kAudioDevicePropertyClockDomain: OUT(UInt32,0);
		case kAudioDevicePropertyDeviceIsAlive: OUT(UInt32,1);
		case kAudioDevicePropertyDeviceIsRunning: {pthread_mutex_lock(&gMutex);UInt32 r=gIOCount>0;pthread_mutex_unlock(&gMutex);OUT(UInt32,r);}
		case kAudioDevicePropertyDeviceCanBeDefaultDevice: OUT(UInt32,input?1:0);
		case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice: OUT(UInt32,0);
		case kAudioDevicePropertyLatency: OUT(UInt32,input?kLatency:0);
		case kAudioDevicePropertySafetyOffset: OUT(UInt32,input?kSafetyOffset:0);
		case kAudioDevicePropertyNominalSampleRate: OUT(Float64,kRate);
		case kAudioDevicePropertyAvailableNominalSampleRates: {AudioValueRange r={kRate,kRate};OUT(AudioValueRange,r);}
		case kAudioDevicePropertyIsHidden: OUT(UInt32,0);
		case kAudioDevicePropertyZeroTimeStampPeriod: OUT(UInt32,kRingFrames);
		case kAudioDevicePropertyClockIsStable: OUT(UInt32,1);
		case kAudioDevicePropertyPreferredChannelsForStereo: {
			if (inSize<8) return kAudioHardwareBadPropertySizeError;
			((UInt32 *)out)[0]=1;((UInt32 *)out)[1]=2;*outSize=8;return 0;
		}
		case kAudioObjectPropertyOwnedObjects:
		case kAudioDevicePropertyStreams:
			if (a->mScope==kAudioObjectPropertyScopeOutput || inSize<4) {*outSize=0;return 0;}
			if (a->mSelector==kAudioObjectPropertyOwnedObjects && inSize>=8) {((AudioObjectID *)out)[0]=kObjStream;((AudioObjectID *)out)[1]=kObjVolume;*outSize=8;return 0;}
			OUT(AudioObjectID,kObjStream);
		case kAudioObjectPropertyControlList:
			if (inSize<4) {*outSize=0;return 0;}
			OUT(AudioObjectID,kObjVolume);
		}
		break;
	case kObjStream:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: OUT(AudioClassID,kAudioObjectClassID);
		case kAudioObjectPropertyClass: OUT(AudioClassID,kAudioStreamClassID);
		case kAudioObjectPropertyOwner: OUT(AudioObjectID,kObjDevice);
		case kAudioObjectPropertyOwnedObjects: *outSize=0;return 0;
		case kAudioObjectPropertyName: OUT(CFStringRef,CFSTR("DMIC"));
		case kAudioStreamPropertyIsActive: OUT(UInt32,1);
		case kAudioStreamPropertyDirection: OUT(UInt32,1);
		case kAudioStreamPropertyTerminalType: OUT(UInt32,kAudioStreamTerminalTypeMicrophone);
		case kAudioStreamPropertyStartingChannel: OUT(UInt32,1);
		case kAudioStreamPropertyLatency: OUT(UInt32,0);
		case kAudioStreamPropertyVirtualFormat:
		case kAudioStreamPropertyPhysicalFormat: OUT(AudioStreamBasicDescription,format());
		case kAudioStreamPropertyAvailableVirtualFormats:
		case kAudioStreamPropertyAvailablePhysicalFormats: {
			AudioStreamRangedDescription r={format(),{kRate,kRate}};OUT(AudioStreamRangedDescription,r);
		}
		}
		break;
	case kObjVolume:
		switch (a->mSelector) {
		case kAudioObjectPropertyBaseClass: OUT(AudioClassID,kAudioLevelControlClassID);
		case kAudioObjectPropertyClass: OUT(AudioClassID,kAudioVolumeControlClassID);
		case kAudioObjectPropertyOwner: OUT(AudioObjectID,kObjDevice);
		case kAudioObjectPropertyOwnedObjects: *outSize=0;return 0;
		case kAudioControlPropertyScope: OUT(AudioObjectPropertyScope,kAudioObjectPropertyScopeInput);
		case kAudioControlPropertyElement: OUT(AudioObjectPropertyElement,kAudioObjectPropertyElementMain);
		case kAudioLevelControlPropertyScalarValue: {pthread_mutex_lock(&gMutex);Float32 v=gVolumeDB/24.0f;pthread_mutex_unlock(&gMutex);OUT(Float32,v);}
		case kAudioLevelControlPropertyDecibelValue: {pthread_mutex_lock(&gMutex);Float32 v=gVolumeDB;pthread_mutex_unlock(&gMutex);OUT(Float32,v);}
		case kAudioLevelControlPropertyDecibelRange: {AudioValueRange r={0.0,24.0};OUT(AudioValueRange,r);}
		case kAudioLevelControlPropertyConvertScalarToDecibels:
			if (inSize<4) return kAudioHardwareBadPropertySizeError;
			*(Float32 *)out=*(Float32 *)out*24.0f;*outSize=4;return 0;
		case kAudioLevelControlPropertyConvertDecibelsToScalar:
			if (inSize<4) return kAudioHardwareBadPropertySizeError;
			*(Float32 *)out=*(Float32 *)out/24.0f;*outSize=4;return 0;
		}
		break;
	}
	return kAudioHardwareUnknownPropertyError;
}

static OSStatus GetPropertyDataSize(AudioServerPlugInDriverRef d,AudioObjectID obj,pid_t pid,const AudioObjectPropertyAddress *a,
		UInt32 qSize,const void *qData,UInt32 *outSize) {
	uint8_t scratch[256];UInt32 n=0;
	if (obj==kObjVolume && (a->mSelector==kAudioLevelControlPropertyConvertScalarToDecibels || a->mSelector==kAudioLevelControlPropertyConvertDecibelsToScalar)) {*outSize=4;return 0;}
	if (obj==kObjPlugIn && a->mSelector==kAudioPlugInPropertyTranslateUIDToDevice) {*outSize=sizeof(AudioObjectID);return 0;}
	OSStatus r=GetPropertyData(d,obj,pid,a,qSize,qData,sizeof(scratch),&n,scratch);
	if (r) return r;
	// CFString results were not retained by us (constant strings), nothing to release
	*outSize=n;
	return 0;
}

static void setGain(Float32 db) {
	if (db<0) db=0; if (db>24) db=24;
	gVolumeDB=db;gGain=powf(10.0f,db/20.0f);
}

static OSStatus SetPropertyData(AudioServerPlugInDriverRef,AudioObjectID obj,pid_t,const AudioObjectPropertyAddress *a,
		UInt32,const void *,UInt32 size,const void *data) {
	if (obj==kObjVolume && size>=4 && (a->mSelector==kAudioLevelControlPropertyScalarValue || a->mSelector==kAudioLevelControlPropertyDecibelValue)) {
		Float32 v=*(const Float32 *)data;
		pthread_mutex_lock(&gMutex);setGain(a->mSelector==kAudioLevelControlPropertyScalarValue?v*24.0f:v);pthread_mutex_unlock(&gMutex);
		AudioObjectPropertyAddress ch[2]={{kAudioLevelControlPropertyScalarValue,kAudioObjectPropertyScopeGlobal,kAudioObjectPropertyElementMain},
			{kAudioLevelControlPropertyDecibelValue,kAudioObjectPropertyScopeGlobal,kAudioObjectPropertyElementMain}};
		gHost->PropertiesChanged(gHost,kObjVolume,2,ch);
		return 0;
	}
	if ((obj==kObjDevice && a->mSelector==kAudioDevicePropertyNominalSampleRate && size>=8 && *(const Float64 *)data==kRate) ||
		(obj==kObjStream && size>=sizeof(AudioStreamBasicDescription))) return 0; // only one format
	return kAudioHardwareUnknownPropertyError;
}

// ---- IO ----
static OSStatus StartIO(AudioServerPlugInDriverRef,AudioObjectID,UInt32) {
	pthread_mutex_lock(&gMutex);
	OSStatus r=0;
	if (gIOCount==0) {
		r=openKext();
		if (!r) {
			kern_return_t kr=IOConnectCallScalarMethod(gConn,0,NULL,0,NULL,NULL);
			if (kr) {LOG("kext start failed 0x%x",kr);r=kAudioHardwareNotRunningError;}
			else {
				// wait for the first DMA progress so the first zero time stamp is valid
				UInt64 f=0,h=0;
				for (int i=0;i<100 && (!position(&f,&h) || f==0);++i) usleep(2000);
				LOG("started, frames %llu",f);
			}
		}
	}
	if (!r) ++gIOCount;
	pthread_mutex_unlock(&gMutex);
	return r;
}

static OSStatus StopIO(AudioServerPlugInDriverRef,AudioObjectID,UInt32) {
	pthread_mutex_lock(&gMutex);
	if (gIOCount && !--gIOCount && gConn) {
		IOConnectCallScalarMethod(gConn,1,NULL,0,NULL,NULL);
		LOG("stopped");
	}
	pthread_mutex_unlock(&gMutex);
	return 0;
}

static OSStatus GetZeroTimeStamp(AudioServerPlugInDriverRef,AudioObjectID,UInt32,Float64 *sampleTime,UInt64 *hostTime,UInt64 *seed) {
	UInt64 frames=0,host=0;
	if (!position(&frames,&host)) {*sampleTime=0;*hostTime=mach_absolute_time();*seed=1;return 0;}
	const UInt64 cycle=frames/kRingFrames*kRingFrames;
	*sampleTime=(Float64)cycle;
	*hostTime=host-(UInt64)((Float64)(frames-cycle)*gTicksPerFrame);
	*seed=1;
	return 0;
}

static OSStatus WillDoIOOperation(AudioServerPlugInDriverRef,AudioObjectID,UInt32,UInt32 op,Boolean *will,Boolean *inPlace) {
	*will=op==kAudioServerPlugInIOOperationReadInput;*inPlace=true;
	return 0;
}

static OSStatus DoIOOperation(AudioServerPlugInDriverRef,AudioObjectID,AudioObjectID,UInt32,UInt32 op,UInt32 frames,
		const AudioServerPlugInIOCycleInfo *cycle,void *main,void *) {
	if (op!=kAudioServerPlugInIOOperationReadInput || !main) return 0;
	Float32 *dst=(Float32 *)main;
	const int32_t *ring=gRing;
	if (!ring) {memset(dst,0,frames*kChannels*4);return 0;}
	const Float32 g=gGain*(0.5f/2147483648.0f);
	UInt64 t=(UInt64)cycle->mInputTime.mSampleTime;
	for (UInt32 i=0;i<frames;++i,++t) {
		const int32_t *s=ring+(t%kRingFrames)*kHwChannels;
		// mic pairs: left = 0+2, right = 1+3
		Float32 l=((Float32)s[0]+(Float32)s[2])*g, r=((Float32)s[1]+(Float32)s[3])*g;
		dst[2*i]=l>1.0f?1.0f:(l<-1.0f?-1.0f:l);
		dst[2*i+1]=r>1.0f?1.0f:(r<-1.0f?-1.0f:r);
	}
	return 0;
}
