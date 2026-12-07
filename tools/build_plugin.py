#!/usr/bin/env python3
"""Build SOFMic.driver (AudioServerPlugIn bundle), ad-hoc signed."""
import plistlib,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
b=ROOT/'build/SOFMic.driver/Contents';(b/'MacOS').mkdir(parents=True,exist_ok=True)
def run(c): print(' '.join(map(str,c)));subprocess.run(list(map(str,c)),check=True)
run(['xcrun','clang','-std=c2x','-O2','-Wall','-Wextra','-Wno-unused-parameter','-arch','x86_64','-bundle',
     '-mmacosx-version-min=12.0','-framework','CoreAudio','-framework','IOKit','-framework','CoreFoundation',
     ROOT/'Plugin/SOFMicPlugin.c','-o',b/'MacOS/SOFMic'])
factory='9E3C6A1C-6F0B-4C6E-9C55-3F5A2B9D7E11'
info={'CFBundleDevelopmentRegion':'en','CFBundleExecutable':'SOFMic','CFBundleIdentifier':'org.sofmic.plugin',
 'CFBundleInfoDictionaryVersion':'6.0','CFBundleName':'SOFMic','CFBundlePackageType':'BNDL','CFBundleShortVersionString':'0.1.0',
 'CFBundleVersion':'0.1.0','CFBundleSupportedPlatforms':['MacOSX'],'LSMinimumSystemVersion':'12.0',
 'CFPlugInFactories':{factory:'SOFMic_Create'},
 'CFPlugInTypes':{'443ABAB8-E7B3-491A-B985-BEB9187030DB':[factory]},
 'AudioServerPlugIn_IOKitUserClients':['SOFMicUserClient']}
(b/'Info.plist').write_bytes(plistlib.dumps(info))
run(['codesign','--force','--sign','-',ROOT/'build/SOFMic.driver'])
