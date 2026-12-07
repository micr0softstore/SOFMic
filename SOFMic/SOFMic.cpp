// SOFMic: minimal internal-microphone (PCH DMIC) driver for Intel cAVS 2.5 (ADL-P) on macOS.
// Boots the Sound Open Firmware DSP image and replays the IPC3 messages Linux sends to open
// the DMIC capture PCM. Coexists with AppleHDA on the same PCI function (own IOMatchCategory):
// it uses spare HDA stream descriptors, never resets the controller and polls instead of
// enabling interrupts. Commands: sudo sysctl debug.sofmic.cmd=N ; log: sysctl -n debug.sofmic.log
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODMACommand.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <libkern/OSAtomic.h>
#include <sys/sysctl.h>
#include <stdarg.h>
#include "replay.h"

extern "C" const uint8_t sofFw[], sofFwEnd[];
__asm__(".section __TEXT,__const\n.p2align 7\n.globl _sofFw\n_sofFw:\n.incbin \"" SOFMIC_FW_PATH "\"\n"
	".globl _sofFwEnd\n_sofFwEnd:\n.text\n");

namespace {
// BAR0 (HDA) layout
constexpr uint32_t GCAP=0x00, INTCTL=0x20, INTSTS=0x24, SD_BASE=0x80, SD_STRIDE=0x20;
constexpr uint32_t SD_CTL=0x0, SD_LPIB=0x4, SD_CBL=0x8, SD_LVI=0xC, SD_FMT=0x12, SD_BDLPL=0x18, SD_BDLPU=0x1C;
constexpr uint32_t SD_RUN=1u<<1, SD_SRST=1u<<0, SD_INTS=0x1Cu, SD_TAG_SHIFT=20;
constexpr uint32_t PP_BASE=0x800, PPCTL=PP_BASE+0x4, PPCTL_GPROCEN=1u<<30, PPCTL_PIE=1u<<31;
constexpr uint32_t SPIB_BASE=0x700, SPBFCCTL=SPIB_BASE+0x4;
// BAR4 (DSP) layout
constexpr uint32_t ADSPCS=0x04, ADSPIC=0x08;
constexpr uint32_t HIPCTDR=0xC0, HIPCTDA=0xC4, HIPCTDD=0xC8, HIPCIDR=0xD0, HIPCIDA=0xD4, HIPCIDD=0xD8, HIPCCTL=0xE8;
constexpr uint32_t BUSY=1u<<31, DONE=1u<<31;
constexpr uint32_t ROM_STATUS=0x80000, UPBOX=0x81000, DOWNBOX=0xA0000;
constexpr uint32_t SSP_BASE=0x10000, SSP_STRIDE=0x1000, SSP_SSC1=0x4, SSP_CBP_CFP=(1u<<24)|(1u<<25);
constexpr uint32_t ROM_IPC_CONTROL=0x01000000, ROM_IPC_PURGE=0x00004000;
constexpr uint32_t FW_READY=0x70000000;
// PCI config
constexpr uint8_t PCI_PGCTL=0x44, PCI_CGCTL=0x48, PGCTL_ADSPPGD=1u<<2, CGCTL_ADSPDCGE=1u<<1;
// capture
constexpr uint32_t CAP_BYTES=0x10000, CAP_PERIOD=0x4000, CAP_CH=4, CAP_FMT=0x0043; // 48k, 32-bit, 4ch
constexpr uint32_t HOST_COMP=0x32;

struct BDLE { uint32_t lo, hi, len, ioc; };
struct DMABuf { IOBufferMemoryDescriptor *md=nullptr; IODMACommand *dc=nullptr; uint8_t *va=nullptr; uint64_t pa=0; size_t len=0; };
}

class SOFMic : public IOService {
	OSDeclareDefaultStructors(SOFMic)
public:
	bool start(IOService *provider) override;
	void stop(IOService *provider) override;
	int command(int cmd);
	void levels(char *out,size_t len);
	static SOFMic *instance;
	static char logBuf[32768];
	static size_t logLen;
	static IOLock *logLock;
	static void log(const char *fmt,...) __attribute__((format(printf,1,2)));
	IOReturn newUserClient(task_t owningTask,void *securityID,UInt32 type,IOUserClient **handler) override;
	int clientStart();
	void clientStop();
	void position(uint64_t *frames,uint64_t *hostTime,uint64_t *isRunning);
	IOMemoryDescriptor *captureMemory() {return cap.md;}
private:
	IOSimpleLock *posLock=nullptr;
	uint64_t totalBytes=0, posHost=0;
	uint32_t lastLpib=0, clients=0;
	void updatePosition();
	IOPCIDevice *pci=nullptr;
	IOMemoryMap *map0=nullptr, *map4=nullptr;
	volatile uint8_t *hda=nullptr, *dsp=nullptr;
	IOLock *lock=nullptr;
	IOWorkLoop *wl=nullptr;
	IOTimerEventSource *timer=nullptr;
	DMABuf fw, fwBdl, cap, capBdl, pageTable;
	bool booted=false, pipeline=false, running=false, ppSaved=false;
	uint32_t ppctlOrig=0;
	uint32_t notifications=0;
public:
	uint32_t loaderIndex=15, loaderTag=9, capIndex=6, capTag=7;
private:
	uint32_t r32(volatile uint8_t *b,uint32_t o) {return *reinterpret_cast<volatile uint32_t *>(b+o);}
	void w32(volatile uint8_t *b,uint32_t o,uint32_t v) {*reinterpret_cast<volatile uint32_t *>(b+o)=v;}
	uint16_t r16(volatile uint8_t *b,uint32_t o) {return *reinterpret_cast<volatile uint16_t *>(b+o);}
	void w16(volatile uint8_t *b,uint32_t o,uint16_t v) {*reinterpret_cast<volatile uint16_t *>(b+o)=v;}
	void upd(volatile uint8_t *b,uint32_t o,uint32_t mask,uint32_t val) {w32(b,o,(r32(b,o)&~mask)|(val&mask));}
	template<typename F> bool poll(F cond,uint32_t timeoutUs) {
		for (uint32_t t=0;;t+=50) {if (cond()) return true; if (t>=timeoutUs) return false; IODelay(50);}
	}
	uint32_t sd(uint32_t index) {return SD_BASE+SD_STRIDE*index;}
	bool alloc(DMABuf &b,size_t len);
	void release(DMABuf &b);
	void probe();
	bool bootFirmware();
	bool corePowerDown();
	bool streamSetup(uint32_t index,uint32_t tag,DMABuf &data,DMABuf &bdl,uint32_t bytes,uint32_t period,uint16_t fmt,bool spib);
	void streamStop(uint32_t index);
	void streamRelease(uint32_t index,bool spib);
	int ipc(uint32_t cmd,const void *payload,uint32_t len,uint32_t *replyErr=nullptr);
	void serviceNotifications();
	bool startCapture();
	void stopCapture();
	void powerDown();
	void timerFired(IOTimerEventSource *);
};

class SOFMicUserClient : public IOUserClient {
	OSDeclareDefaultStructors(SOFMicUserClient)
	SOFMic *owner=nullptr;
	bool started=false;
public:
	bool start(IOService *provider) override {
		owner=OSDynamicCast(SOFMic,provider);
		return owner && IOUserClient::start(provider);
	}
	IOReturn clientClose() override {
		if (started) owner->clientStop();
		started=false;
		terminate();
		return kIOReturnSuccess;
	}
	IOReturn clientDied() override {return clientClose();}
	IOReturn clientMemoryForType(UInt32 type,IOOptionBits *options,IOMemoryDescriptor **memory) override {
		IOMemoryDescriptor *md=owner->captureMemory();
		if (type!=0 || !md) return kIOReturnBadArgument;
		md->retain();*memory=md;*options=kIOMapReadOnly;
		return kIOReturnSuccess;
	}
	IOReturn externalMethod(uint32_t selector,IOExternalMethodArguments *args,IOExternalMethodDispatch *,OSObject *,void *) override {
		switch (selector) {
		case 0: // start capture
			if (started) return kIOReturnSuccess;
			if (owner->clientStart()) return kIOReturnIOError;
			started=true;return kIOReturnSuccess;
		case 1: // stop capture
			if (started) owner->clientStop();
			started=false;return kIOReturnSuccess;
		case 2: // position: frames, host time, running
			if (args->scalarOutputCount<3) return kIOReturnBadArgument;
			owner->position(&args->scalarOutput[0],&args->scalarOutput[1],&args->scalarOutput[2]);
			return kIOReturnSuccess;
		}
		return kIOReturnUnsupported;
	}
};
OSDefineMetaClassAndStructors(SOFMicUserClient, IOUserClient)

OSDefineMetaClassAndStructors(SOFMic, IOService)
SOFMic *SOFMic::instance=nullptr;
char SOFMic::logBuf[32768];
size_t SOFMic::logLen=0;
IOLock *SOFMic::logLock=nullptr;

void SOFMic::log(const char *fmt,...) {
	char line[256];
	va_list ap;va_start(ap,fmt);vsnprintf(line,sizeof(line),fmt,ap);va_end(ap);
	IOLog("SOFMic: %s\n",line);
	if (!logLock) return;
	IOLockLock(logLock);
	size_t n=strlen(line);
	if (logLen+n+2>sizeof(logBuf)) logLen=0; // wrap: start over
	memcpy(logBuf+logLen,line,n);logLen+=n;logBuf[logLen++]='\n';logBuf[logLen]=0;
	IOLockUnlock(logLock);
}

// ---- sysctl interface ----
static int sysctlCmd SYSCTL_HANDLER_ARGS {
	int v=0;
	int err=sysctl_handle_int(oidp,&v,0,req);
	if (err || !req->newptr) return err;
	return SOFMic::instance ? SOFMic::instance->command(v) : ENODEV;
}
static int sysctlLog SYSCTL_HANDLER_ARGS {
	if (req->newptr) return EPERM;
	IOLockLock(SOFMic::logLock);
	int err=SYSCTL_OUT(req,SOFMic::logBuf,SOFMic::logLen+1);
	IOLockUnlock(SOFMic::logLock);
	return err;
}
static int sysctlLevels SYSCTL_HANDLER_ARGS {
	char out[256]="not running";
	if (SOFMic::instance) SOFMic::instance->levels(out,sizeof(out));
	return SYSCTL_OUT(req,out,strlen(out)+1);
}
static int sysctlCfg SYSCTL_HANDLER_ARGS {
	if (!SOFMic::instance) return ENODEV;
	uint32_t *p=nullptr;
	switch (arg2) {case 0:p=&SOFMic::instance->capIndex;break;case 1:p=&SOFMic::instance->capTag;break;
		case 2:p=&SOFMic::instance->loaderIndex;break;default:p=&SOFMic::instance->loaderTag;break;}
	int v=static_cast<int>(*p);
	int err=sysctl_handle_int(oidp,&v,0,req);
	if (!err && req->newptr) { if (v<0 || v>15) return EINVAL; *p=static_cast<uint32_t>(v); }
	return err;
}
SYSCTL_DECL(_debug);
SYSCTL_NODE(_debug, OID_AUTO, sofmic, CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, "SOFMic");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, cmd, CTLTYPE_INT|CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, 0, sysctlCmd, "I", "1 probe, 2 boot, 3 start, 4 stop, 5 power down, 9 clear log");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, log, CTLTYPE_STRING|CTLFLAG_RD|CTLFLAG_LOCKED, nullptr, 0, sysctlLog, "A", "log");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, levels, CTLTYPE_STRING|CTLFLAG_RD|CTLFLAG_LOCKED, nullptr, 0, sysctlLevels, "A", "levels");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, cap_index, CTLTYPE_INT|CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, 0, sysctlCfg, "I", "");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, cap_tag, CTLTYPE_INT|CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, 1, sysctlCfg, "I", "");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, loader_index, CTLTYPE_INT|CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, 2, sysctlCfg, "I", "");
SYSCTL_PROC(_debug_sofmic, OID_AUTO, loader_tag, CTLTYPE_INT|CTLFLAG_RW|CTLFLAG_LOCKED, nullptr, 3, sysctlCfg, "I", "");
static sysctl_oid *const oids[]={&sysctl__debug_sofmic,&sysctl__debug_sofmic_cmd,&sysctl__debug_sofmic_log,
	&sysctl__debug_sofmic_levels,&sysctl__debug_sofmic_cap_index,&sysctl__debug_sofmic_cap_tag,
	&sysctl__debug_sofmic_loader_index,&sysctl__debug_sofmic_loader_tag};

// ---- lifecycle ----
bool SOFMic::start(IOService *provider) {
	if (!IOService::start(provider)) return false;
	pci=OSDynamicCast(IOPCIDevice,provider);
	if (!pci || instance) return false;
	logLock=IOLockAlloc();lock=IOLockAlloc();posLock=IOSimpleLockAlloc();
	map0=pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress0);
	map4=pci->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress4);
	if (!map0 || !map4 || map4->getLength()<0x100000) {
		log("BAR mapping failed (bar0 %p bar4 %p)",map0,map4);
		OSSafeReleaseNULL(map0);OSSafeReleaseNULL(map4);
		return false;
	}
	hda=reinterpret_cast<volatile uint8_t *>(map0->getVirtualAddress());
	dsp=reinterpret_cast<volatile uint8_t *>(map4->getVirtualAddress());
	wl=IOWorkLoop::workLoop();
	timer=IOTimerEventSource::timerEventSource(this,OSMemberFunctionCast(IOTimerEventSource::Action,this,&SOFMic::timerFired));
	if (!wl || !timer || wl->addEventSource(timer)!=kIOReturnSuccess) return false;
	if (!alloc(cap,CAP_BYTES) || !alloc(pageTable,PAGE_SIZE)) {log("no DMA memory for capture");return false;}
	instance=this;
	for (auto o : oids) sysctl_register_oid(o);
	log("loaded: class 0x%06x bar0 %llu KB bar4 %llu KB fw %lu bytes, %u replay messages",
		pci->configRead32(0x08)>>8,map0->getLength()>>10,map4->getLength()>>10,
		static_cast<unsigned long>(sofFwEnd-sofFw),sofReplayCount);
	registerService();
	return true;
}

void SOFMic::stop(IOService *provider) {
	for (int i=sizeof(oids)/sizeof(oids[0])-1;i>=0;--i) sysctl_unregister_oid(oids[i]);
	IOLockLock(lock);powerDown();IOLockUnlock(lock);
	instance=nullptr;
	if (timer) {timer->cancelTimeout();wl->removeEventSource(timer);OSSafeReleaseNULL(timer);}
	OSSafeReleaseNULL(wl);
	release(fw);release(fwBdl);release(cap);release(capBdl);release(pageTable);
	OSSafeReleaseNULL(map0);OSSafeReleaseNULL(map4);
	IOService::stop(provider);
}

bool SOFMic::alloc(DMABuf &b,size_t len) {
	if (b.md && b.len>=len) return true;
	release(b);
	b.md=IOBufferMemoryDescriptor::withOptions(kIODirectionInOut|kIOMemoryPhysicallyContiguous,len,PAGE_SIZE);
	if (!b.md) return false;
	b.dc=IODMACommand::withSpecification(kIODMACommandOutputHost64,64,0,IODMACommand::kMapped,0,1);
	if (!b.dc || b.dc->setMemoryDescriptor(b.md,true)!=kIOReturnSuccess) {release(b);return false;}
	UInt64 off=0;IODMACommand::Segment64 seg;UInt32 n=1;
	if (b.dc->gen64IOVMSegments(&off,&seg,&n)!=kIOReturnSuccess || n!=1 || seg.fLength<len) {
		log("DMA buffer of %lu bytes is not one segment",static_cast<unsigned long>(len));release(b);return false;
	}
	b.va=static_cast<uint8_t *>(b.md->getBytesNoCopy());b.pa=seg.fIOVMAddr;b.len=len;
	bzero(b.va,len);
	return true;
}

void SOFMic::release(DMABuf &b) {
	if (b.dc) {b.dc->clearMemoryDescriptor();OSSafeReleaseNULL(b.dc);}
	OSSafeReleaseNULL(b.md);
	b.va=nullptr;b.pa=0;b.len=0;
}

// ---- commands ----
int SOFMic::command(int cmd) {
	IOLockLock(lock);
	int ret=0;
	switch (cmd) {
	case 1: probe();break;
	case 2: if (!booted && !bootFirmware()) ret=EIO; break;
	case 3:
		if (!booted && !bootFirmware()) {ret=EIO;break;}
		if (!running && !startCapture()) {ret=EIO;break;}
		for (int i=0;i<5;++i) {IOSleep(100);log("lpib %u",r32(hda,sd(capIndex)+SD_LPIB));}
		{char l[256];levels(l,sizeof(l));log("%s",l);}
		break;
	case 4: stopCapture();break;
	case 5: powerDown();break;
	case 9: IOLockLock(logLock);logLen=0;logBuf[0]=0;IOLockUnlock(logLock);break;
	default: ret=EINVAL;
	}
	IOLockUnlock(lock);
	return ret;
}

void SOFMic::probe() {
	log("--- probe");
	log("PCI vid/did %08x class %08x PGCTL(0x44) %08x CGCTL(0x48) %08x cmd %04x",pci->configRead32(0),
		pci->configRead32(8),pci->configRead32(PCI_PGCTL),pci->configRead32(PCI_CGCTL),pci->configRead16(4));
	uint16_t gcap=r16(hda,GCAP);
	log("GCAP %04x (oss %u iss %u) INTCTL %08x INTSTS %08x PPCTL %08x SPBFCCTL %08x",gcap,(gcap>>12)&0xF,(gcap>>8)&0xF,
		r32(hda,INTCTL),r32(hda,INTSTS),r32(hda,PPCTL),r32(hda,SPBFCCTL));
	const uint32_t streams=((gcap>>12)&0xF)+((gcap>>8)&0xF);
	for (uint32_t i=0;i<streams && i<16;++i) {
		const uint32_t o=sd(i);
		log("SD%-2u %s ctl %08x lpib %08x cbl %08x lvi %04x fmt %04x bdl %08x%08x",i,i<((gcap>>8)&0xF)?"in ":"out",
			r32(hda,o+SD_CTL),r32(hda,o+SD_LPIB),r32(hda,o+SD_CBL),r16(hda,o+SD_LVI),r16(hda,o+SD_FMT),
			r32(hda,o+SD_BDLPU),r32(hda,o+SD_BDLPL));
	}
	log("ADSPCS %08x ADSPIC %08x ROM_STATUS %08x HIPCTDR %08x HIPCTDA %08x HIPCIDR %08x HIPCIDA %08x HIPCCTL %08x",
		r32(dsp,ADSPCS),r32(dsp,ADSPIC),r32(dsp,ROM_STATUS),r32(dsp,HIPCTDR),r32(dsp,HIPCTDA),r32(dsp,HIPCIDR),
		r32(dsp,HIPCIDA),r32(dsp,HIPCCTL));
	log("state: booted %d pipeline %d running %d notifications %u; capture SD%u tag %u, loader SD%u tag %u",
		booted,pipeline,running,notifications,capIndex,capTag,loaderIndex,loaderTag);
}

bool SOFMic::streamSetup(uint32_t index,uint32_t tag,DMABuf &data,DMABuf &bdl,uint32_t bytes,uint32_t period,uint16_t fmt,bool spib) {
	const uint32_t o=sd(index);
	if (r32(hda,o+SD_CTL)&SD_RUN || r32(hda,o+SD_BDLPL) || r32(hda,o+SD_BDLPU)) {
		log("SD%u is in use (ctl %08x bdl %08x%08x): refusing",index,r32(hda,o+SD_CTL),r32(hda,o+SD_BDLPU),r32(hda,o+SD_BDLPL));
		return false;
	}
	if (!alloc(bdl,PAGE_SIZE)) return false;
	upd(hda,PPCTL,1u<<index,1u<<index);              // decouple: host DMA serves the DSP
	upd(hda,o+SD_CTL,0x00FFFFFF&(SD_INTS|SD_RUN),0);
	w32(hda,o+SD_CTL,(r32(hda,o+SD_CTL)&0x00FFFFFF)|(SD_INTS<<24)); // clear status
	upd(hda,o+SD_CTL,0x00FFFFFF&SD_SRST,SD_SRST);
	if (!poll([&]{return r32(hda,o+SD_CTL)&SD_SRST;},5000)) {log("SD%u reset enter timeout (ctl %08x)",index,r32(hda,o+SD_CTL));upd(hda,o+SD_CTL,0x00FFFFFF&SD_SRST,0);upd(hda,PPCTL,1u<<index,0);return false;}
	IODelay(5);
	upd(hda,o+SD_CTL,0x00FFFFFF&SD_SRST,0);
	if (!poll([&]{return !(r32(hda,o+SD_CTL)&SD_SRST);},5000)) {log("SD%u reset leave timeout",index);upd(hda,PPCTL,1u<<index,0);return false;}
	auto *e=reinterpret_cast<BDLE *>(bdl.va);
	uint32_t n=0;
	for (uint32_t off=0;off<bytes && n<256;off+=period,++n) {
		const uint64_t a=data.pa+off;
		e[n]={static_cast<uint32_t>(a),static_cast<uint32_t>(a>>32),(bytes-off<period)?bytes-off:period,0};
	}
	upd(hda,o+SD_CTL,0x00F00000,tag<<SD_TAG_SHIFT);
	w32(hda,o+SD_CBL,bytes);
	w16(hda,o+SD_FMT,fmt);
	w16(hda,o+SD_LVI,static_cast<uint16_t>(n-1));
	w32(hda,o+SD_BDLPL,static_cast<uint32_t>(bdl.pa));
	w32(hda,o+SD_BDLPU,static_cast<uint32_t>(bdl.pa>>32));
	if (spib) {upd(hda,SPBFCCTL,1u<<index,1u<<index);w32(hda,SPIB_BASE+0x8+0x8*index,bytes);}
	return true;
}

void SOFMic::streamStop(uint32_t index) {
	const uint32_t o=sd(index);
	upd(hda,o+SD_CTL,0x00FFFFFF&(SD_RUN|SD_INTS),0);
	if (!poll([&]{return !(r32(hda,o+SD_CTL)&SD_RUN);},5000)) log("SD%u stop timeout",index);
	w32(hda,o+SD_CTL,(r32(hda,o+SD_CTL)&0x00FFFFFF)|(SD_INTS<<24));
}

void SOFMic::streamRelease(uint32_t index,bool spib) {
	const uint32_t o=sd(index);
	streamStop(index);
	if (spib) {w32(hda,SPIB_BASE+0x8+0x8*index,0);upd(hda,SPBFCCTL,1u<<index,0);}
	w32(hda,o+SD_BDLPL,0);w32(hda,o+SD_BDLPU,0);
	upd(hda,o+SD_CTL,0x00F00000,0);
	upd(hda,PPCTL,1u<<index,0);
}

bool SOFMic::corePowerDown() {
	upd(dsp,ADSPCS,1u<<8,1u<<8);   // stall
	upd(dsp,ADSPCS,1u<<0,1u<<0);   // reset
	poll([&]{return r32(dsp,ADSPCS)&1u;},50000);
	upd(dsp,ADSPCS,1u<<16,0);      // SPA off
	bool ok=poll([&]{return !(r32(dsp,ADSPCS)&(1u<<24));},50000);
	log("core 0 down: ADSPCS %08x",r32(dsp,ADSPCS));
	return ok;
}

bool SOFMic::bootFirmware() {
	log("--- boot firmware");
	const uint8_t *img=sofFw;const size_t total=sofFwEnd-sofFw;
	uint32_t magic,extSize;memcpy(&magic,img,4);memcpy(&extSize,img+4,4);
	if (magic!=0x6e614d58 || extSize>=total) {log("bad firmware image (magic %08x ext %u)",magic,extSize);return false;}
	const size_t payload=total-extSize;
	if (!alloc(fw,payload)) {log("no DMA memory for firmware");return false;}
	memcpy(fw.va,img+extSize,payload);
	if (r32(dsp,ADSPCS)==0xFFFFFFFF) {log("DSP BAR reads all ones: controller powered down?");return false;}
	if (r32(dsp,ADSPCS)&(1u<<24)) corePowerDown();

	if (!ppSaved) {ppctlOrig=r32(hda,PPCTL);ppSaved=true;}
	upd(hda,PPCTL,PPCTL_GPROCEN|PPCTL_PIE,PPCTL_GPROCEN);
	// pre-boot: disable DSP dynamic clock gating and power gating (as Linux)
	pci->configWrite32(PCI_CGCTL,pci->configRead32(PCI_CGCTL)&~CGCTL_ADSPDCGE);
	pci->configWrite32(PCI_PGCTL,pci->configRead32(PCI_PGCTL)|PGCTL_ADSPPGD);

	bool ok=false;
	if (!streamSetup(loaderIndex,loaderTag,fw,fwBdl,static_cast<uint32_t>(payload),static_cast<uint32_t>(payload/2),0x40,true)) goto out;
	for (int attempt=0;attempt<3 && !ok;++attempt) {
		log("attempt %d: ADSPCS %08x",attempt,r32(dsp,ADSPCS));
		upd(dsp,ADSPCS,1u<<16,1u<<16);
		if (!poll([&]{return r32(dsp,ADSPCS)&(1u<<24);},50000)) {log("core 0 power up timeout ADSPCS %08x",r32(dsp,ADSPCS));continue;}
		for (uint32_t i=0;i<3;++i) upd(dsp,SSP_BASE+SSP_STRIDE*i+SSP_SSC1,SSP_CBP_CFP,SSP_CBP_CFP);
		w32(dsp,HIPCIDR,BUSY|ROM_IPC_CONTROL|ROM_IPC_PURGE|((loaderTag-1)<<9));
		upd(dsp,ADSPCS,1u<<0,0);
		if (!poll([&]{return !(r32(dsp,ADSPCS)&1u);},50000)) {log("core 0 reset leave timeout");corePowerDown();continue;}
		upd(dsp,ADSPCS,1u<<8,0);
		if (!poll([&]{return r32(dsp,HIPCIDA)&DONE;},500000)) {log("ROM did not ack (HIPCIDA %08x ROM %08x)",r32(dsp,HIPCIDA),r32(dsp,ROM_STATUS));corePowerDown();continue;}
		upd(dsp,HIPCIDA,DONE,DONE);
		if (!poll([&]{return (r32(dsp,ROM_STATUS)&0xFFFFFF)==1;},300000)) {log("ROM init timeout ROM %08x",r32(dsp,ROM_STATUS));corePowerDown();continue;}
		log("ROM init done: %08x",r32(dsp,ROM_STATUS));
		ok=true;
	}
	if (!ok) goto out;
	ok=false;
	log("code loader DMA starting");
	upd(hda,sd(loaderIndex)+SD_CTL,0x00FFFFFF&SD_RUN,SD_RUN);
	if (poll([&]{return (r32(dsp,ROM_STATUS)&0xFFFFFF)==5;},3000000)) {log("FW_ENTERED: %08x",r32(dsp,ROM_STATUS));ok=true;}
	else log("FW_ENTERED timeout ROM %08x lpib %08x",r32(dsp,ROM_STATUS),r32(hda,sd(loaderIndex)+SD_LPIB));
	streamRelease(loaderIndex,true);
	if (!ok) {corePowerDown();goto out;}
	ok=false;
	{
		uint32_t msg=0;
		if (poll([&]{msg=r32(dsp,HIPCTDR);return msg&BUSY;},1000000)) {
			log("DSP message %08x (ext %08x)",msg&0x7FFFFFFF,r32(dsp,HIPCTDD));
			w32(dsp,HIPCTDR,msg|BUSY);upd(dsp,HIPCTDA,DONE,DONE);
			ok=(msg&0x7FFFFFFF)==FW_READY;
		} else log("no FW_READY (ROM %08x)",r32(dsp,ROM_STATUS));
	}
	if (!ok) {corePowerDown();goto out;}
	booted=true;
	log("firmware booted");
	timer->setTimeoutMS(10);
out:
	// post-boot: restore clock/power gating
	pci->configWrite32(PCI_CGCTL,pci->configRead32(PCI_CGCTL)|CGCTL_ADSPDCGE);
	pci->configWrite32(PCI_PGCTL,pci->configRead32(PCI_PGCTL)&~PGCTL_ADSPPGD);
	if (!booted) {upd(hda,PPCTL,PPCTL_GPROCEN|PPCTL_PIE,ppctlOrig);}
	release(fw);
	return booted;
}

void SOFMic::serviceNotifications() {
	const uint32_t msg=r32(dsp,HIPCTDR);
	if (!(msg&BUSY) || msg==0xFFFFFFFF) return;
	if (++notifications<=20) log("DSP notification %08x ext %08x",msg&0x7FFFFFFF,r32(dsp,HIPCTDD));
	w32(dsp,HIPCTDR,msg|BUSY);
	upd(dsp,HIPCTDA,DONE,DONE);
}

void SOFMic::timerFired(IOTimerEventSource *) {
	if (IOLockTryLock(lock)) {
		if (booted) serviceNotifications();
		if (running) updatePosition();
		IOLockUnlock(lock);
	}
	if (booted) timer->setTimeoutMS(10);
}

int SOFMic::ipc(uint32_t cmd,const void *payload,uint32_t len,uint32_t *replyErr) {
	if (!poll([&]{serviceNotifications();return !(r32(dsp,HIPCIDR)&BUSY);},100000)) {log("ipc %08x: doorbell busy",cmd);return -1;}
	const uint32_t hdr[2]={8+len,cmd};
	w32(dsp,DOWNBOX,hdr[0]);w32(dsp,DOWNBOX+4,hdr[1]);
	for (uint32_t i=0;i<len;i+=4) {uint32_t v=0;memcpy(&v,static_cast<const uint8_t *>(payload)+i,len-i<4?len-i:4);w32(dsp,DOWNBOX+8+i,v);}
	w32(dsp,HIPCIDR,BUSY);
	if (!poll([&]{serviceNotifications();return r32(dsp,HIPCIDA)&DONE;},500000)) {log("ipc %08x: no reply",cmd);return -1;}
	const uint32_t size=r32(dsp,UPBOX),rcmd=r32(dsp,UPBOX+4);
	const int32_t err=static_cast<int32_t>(r32(dsp,UPBOX+8));
	upd(dsp,HIPCIDA,DONE,DONE);
	if (replyErr) *replyErr=static_cast<uint32_t>(err);
	if (err) log("ipc %08x (%u bytes): reply %08x size %u error %d",cmd,8+len,rcmd,size,err);
	return err;
}

bool SOFMic::startCapture() {
	log("--- start capture");
	if (!alloc(cap,CAP_BYTES) || !alloc(pageTable,PAGE_SIZE)) {log("no DMA memory for capture");return false;}
	if (!streamSetup(capIndex,capTag,cap,capBdl,CAP_BYTES,CAP_PERIOD,CAP_FMT,false)) return false;
	// SOF page table: 20-bit page frame numbers packed 2.5 bytes each
	for (uint32_t i=0;i<CAP_BYTES/PAGE_SIZE;++i) {
		const uint32_t pfn=static_cast<uint32_t>((cap.pa+i*PAGE_SIZE)>>12);
		uint8_t *pg=pageTable.va+(i*5)/2;
		if (i&1) {pg[0]=static_cast<uint8_t>((pg[0]&0x0F)|((pfn<<4)&0xF0));pg[1]=static_cast<uint8_t>(pfn>>4);pg[2]=static_cast<uint8_t>(pfn>>12);}
		else {pg[0]=static_cast<uint8_t>(pfn);pg[1]=static_cast<uint8_t>(pfn>>8);pg[2]=static_cast<uint8_t>((pg[2]&0xF0)|((pfn>>16)&0x0F));}
	}
	for (unsigned i=0;i<sofReplayCount;++i) {
		const auto &m=sofReplay[i];
		if (m.cmd==0x60040000) continue;                           // trigger after the DMA runs
		if (pipeline && m.cmd!=0x60010000) continue;               // objects already exist
		uint8_t buf[512];
		if (m.size>sizeof(buf)) {log("replay %u too large",i);return false;}
		memcpy(buf,m.payload,m.size);
		if (m.cmd==0x60010000) {                                   // PCM_PARAMS: our buffer and stream tag
			const uint32_t pa=static_cast<uint32_t>(pageTable.pa),pages=CAP_BYTES/PAGE_SIZE,size=CAP_BYTES;
			const uint16_t tag=static_cast<uint16_t>(capTag);
			memcpy(buf+24,&pa,4);memcpy(buf+28,&pages,4);memcpy(buf+32,&size,4);memcpy(buf+64,&tag,2);
		}
		if (ipc(m.cmd,buf,m.size)) {log("replay %u (cmd %08x) failed",i,m.cmd);return false;}
		if (m.cmd==0x30130000) pipeline=true;
	}
	upd(hda,sd(capIndex)+SD_CTL,0x00FFFFFF&SD_RUN,SD_RUN);
	if (!poll([&]{return r32(hda,sd(capIndex)+SD_CTL)&SD_RUN;},5000)) log("capture RUN not set");
	const uint32_t comp=HOST_COMP;
	if (ipc(0x60040000,&comp,4)) {streamStop(capIndex);return false;}
	IOSimpleLockLock(posLock);
	lastLpib=0;totalBytes=0;posHost=mach_absolute_time();
	IOSimpleLockUnlock(posLock);
	running=true;
	return true;
}

void SOFMic::stopCapture() {
	if (!running) return;
	const uint32_t comp=HOST_COMP;
	ipc(0x60050000,&comp,4);
	streamStop(capIndex);
	ipc(0x60030000,&comp,4);
	streamRelease(capIndex,false);
	running=false;
	log("capture stopped");
}

void SOFMic::powerDown() {
	if (!dsp) return;
	stopCapture();
	if (booted) {booted=false;pipeline=false;corePowerDown();}
	if (ppSaved) {upd(hda,PPCTL,PPCTL_GPROCEN|PPCTL_PIE,ppctlOrig);}
}

void SOFMic::levels(char *out,size_t len) {
	if (!running || !cap.va) {snprintf(out,len,"not running");return;}
	const int32_t *s=reinterpret_cast<const int32_t *>(cap.va);
	const uint32_t frames=CAP_BYTES/(4*CAP_CH);
	uint64_t sum[CAP_CH]={};int32_t peak[CAP_CH]={};
	for (uint32_t f=0;f<frames;++f) for (uint32_t c=0;c<CAP_CH;++c) {
		int32_t v=s[f*CAP_CH+c]>>16;int32_t a=v<0?-v:v;
		sum[c]+=static_cast<uint64_t>(static_cast<int64_t>(v)*v);if (a>peak[c]) peak[c]=a;
	}
	int n=snprintf(out,len,"lpib %u",r32(hda,sd(capIndex)+SD_LPIB));
	for (uint32_t c=0;c<CAP_CH && n>0 && static_cast<size_t>(n)<len;++c) {
		// integer RMS in 16-bit units
		uint64_t mean=sum[c]/frames,r=0;while ((r+1)*(r+1)<=mean) ++r;
		n+=snprintf(out+n,len-n,"  ch%u rms %llu peak %d",c,r,peak[c]);
	}
}

// ---- kext metadata ----
#include <mach/kmod.h>
extern "C" kern_return_t sofmicStart(kmod_info_t *,void *) {return KERN_SUCCESS;}
extern "C" kern_return_t sofmicStop(kmod_info_t *,void *) {return KERN_SUCCESS;}
KMOD_EXPLICIT_DECL(org.sofmic.SOFMic, "0.1.0", sofmicStart, sofmicStop)
extern "C" {
__attribute__((visibility("hidden"))) kmod_start_func_t *_realmain = sofmicStart;
__attribute__((visibility("hidden"))) kmod_stop_func_t *_antimain = sofmicStop;
__attribute__((visibility("hidden"))) int _kext_apple_cc = __APPLE_CC__;
}

// ---- user client support ----
IOReturn SOFMic::newUserClient(task_t owningTask,void *securityID,UInt32 type,IOUserClient **handler) {
	auto *c=OSTypeAlloc(SOFMicUserClient);
	if (!c) return kIOReturnNoMemory;
	if (!c->initWithTask(owningTask,securityID,type) || !c->attach(this)) {c->release();return kIOReturnError;}
	if (!c->start(this)) {c->detach(this);c->release();return kIOReturnError;}
	*handler=c;
	return kIOReturnSuccess;
}

int SOFMic::clientStart() {
	IOLockLock(lock);
	int ret=0;
	for (int attempt=0;!booted && attempt<5;++attempt) {
		if (attempt) {log("boot retry %d",attempt);IOSleep(200);}
		bootFirmware();
	}
	if (!booted) ret=EIO;
	else if (!running && !startCapture()) ret=EIO;
	if (!ret) ++clients;
	IOLockUnlock(lock);
	log("client start: %d (clients %u)",ret,clients);
	return ret;
}

void SOFMic::clientStop() {
	IOLockLock(lock);
	if (clients && !--clients) powerDown();
	IOLockUnlock(lock);
	log("client stop (clients %u)",clients);
}

void SOFMic::updatePosition() {
	IOSimpleLockLock(posLock);
	const uint32_t l=r32(hda,sd(capIndex)+SD_LPIB);
	if (l<CAP_BYTES) {
		totalBytes+=(l+CAP_BYTES-lastLpib)%CAP_BYTES;
		lastLpib=l;posHost=mach_absolute_time();
	}
	IOSimpleLockUnlock(posLock);
}

void SOFMic::position(uint64_t *frames,uint64_t *hostTime,uint64_t *isRunning) {
	if (running) updatePosition();
	IOSimpleLockLock(posLock);
	*frames=totalBytes/(4*CAP_CH);*hostTime=posHost;
	IOSimpleLockUnlock(posLock);
	*isRunning=running;
}
