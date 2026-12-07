#!/usr/bin/env python3
"""Build SOFMic.kext (x86_64) with the MacKernelSDK from the WhateverXe checkout."""
import os,plistlib,subprocess,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
SDK=Path(os.environ.get('SOFMIC_SDK',ROOT/'MacKernelSDK'))
FW=ROOT/'firmware/sof-adl.ri'
if not FW.exists(): sys.exit('missing firmware/sof-adl.ri (see README)')
if not (SDK/'Headers').exists(): sys.exit('missing MacKernelSDK (clone it into ./MacKernelSDK or set SOFMIC_SDK)')
OUT=ROOT/'build';OBJ=OUT/'obj';OBJ.mkdir(parents=True,exist_ok=True)
def run(c): print(' '.join(map(str,c)));subprocess.run(list(map(str,c)),check=True)
cflags=['xcrun','clang++','-arch','x86_64','-std=c++17','-O2','-g','-mkernel','-fapple-kext','-fno-exceptions','-fno-rtti',
 '-fno-stack-protector','-fno-builtin','-fno-asynchronous-unwind-tables','-mno-red-zone','-nostdinc','-DKERNEL',
 '-DKERNEL_PRIVATE','-D__APPLE__','-D__MACH__','-I'+str(SDK/'Headers'),'-mmacosx-version-min=10.15','-Wall','-Wextra',
 '-Wno-unused-parameter','-Wno-deprecated-declarations','-Wno-ossharedptr-misuse','-DSOFMIC_FW_PATH="%s"'%FW,'-ffile-prefix-map=%s=.'%ROOT]
run(cflags+['-c',ROOT/'SOFMic/SOFMic.cpp','-o',OBJ/'SOFMic.o'])
k=OUT/'SOFMic.kext/Contents';(k/'MacOS').mkdir(parents=True,exist_ok=True)
run(['xcrun','ld','-arch','x86_64','-kext','-undefined','dynamic_lookup','-no_fixup_chains','-macos_version_min','10.15',
 '-o',k/'MacOS/SOFMic',OBJ/'SOFMic.o',SDK/'Library/x86_64/libkmod.a'])
info={'CFBundleDevelopmentRegion':'en','CFBundleExecutable':'SOFMic','CFBundleIdentifier':'org.sofmic.SOFMic',
 'CFBundleInfoDictionaryVersion':'6.0','CFBundleName':'SOFMic','CFBundlePackageType':'KEXT','CFBundleShortVersionString':'0.1.0',
 'CFBundleVersion':'0.1.0','OSBundleRequired':'Root',
 'IOKitPersonalities':{'SOFMic':{'CFBundleIdentifier':'org.sofmic.SOFMic','IOClass':'SOFMic','IOProviderClass':'IOPCIDevice',
   'IOPCIMatch':'0x51c88086','IOPCIClassMatch':'0x04038000&0xffffff00','IOMatchCategory':'SOFMic','IOProbeScore':0}},
 'OSBundleLibraries':{'com.apple.kpi.bsd':'12.0.0','com.apple.kpi.iokit':'12.0.0','com.apple.kpi.libkern':'12.0.0',
   'com.apple.kpi.mach':'12.0.0','com.apple.iokit.IOPCIFamily':'2.9'}}
(k/'Info.plist').write_bytes(plistlib.dumps(info))
r=subprocess.run(['nm','-u',str(k/'MacOS/SOFMic')],capture_output=True,text=True).stdout
print('undefined symbols:\n'+r)
