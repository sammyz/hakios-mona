#!/bin/bash
# stage-cc.sh BASE_STAGE NEW_STAGE -- Apple's CommCenter instead of hk_telephony: texts and calls (mona, mdm_cc=1).
#
# Takes a stage that build.sh made (hard links to it are not made: everything is copied), puts in what CommCenter
# needs, and takes out our own answerers for the telephony services (com.hakios.cell, com.hakios.telephony). From
# Apple's own files, none of which are in this tree:
#   $IOS/rootfs.dmg                 carrier bundles, callservicesd, the launchd jobs
#   $FW/Mav17-*.bbfw                the baseband firmware CommCenter wants to see before it talks to a modem. Nothing
#                                   of it reaches the phone's modem, which runs from its own storage; the one large
#                                   file (qdsp6sw.mbn) is cut to its first 64 KB
# CARRIERS (7z patterns under Carrier Bundles/iPhone) chooses the operators; the default is AT&T's.
# The call audio program needs the 3GPP EVS code (TS 26.443, float) (not in this tree, its licence is its own): lib_com, lib_dec, lib_enc
# and, built from them, libevs.a, in third_party/evs.
# Then:  tools/apfs/mkapfs.py -z --plain fw -o root.apfs redwood=NEW_STAGE
# Boot arguments: mdm_cc=1 sbx=2 mdm_ims=1 umi_rtpok=1 mic=4
set -euo pipefail
cd "$(dirname "$0")"
[ $# = 2 ] || { sed -n '2,18p' "$0"; exit 1; }
BASE=$(realpath "$1"); STAGE=$(realpath -m "$2")
[ "$BASE" != "$STAGE" ] && [ ! -e "$STAGE" ] || { echo "stage-cc.sh: $STAGE is there already"; exit 1; }
IOS=${IOS:-../sysimage}
FW=${FW:-../fw-baseband}
EVS=${EVS:-third_party/evs}
read -ra CARRIERS <<< "${CARRIERS:-ATT*_US.bundle 310150* 310170* 310280* 310410* 310560*}"
CB="System/Library/Carrier Bundles/iPhone"
CSD=System/Library/PrivateFrameworks/TelephonyUtilities.framework/callservicesd
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

cp -a "$BASE" "$STAGE"

echo "stage-cc.sh: Apple's files, from rootfs.dmg"
want=("$CB/Default.bundle" "$CB/Unknown.bundle")
for c in "${CARRIERS[@]}"; do want+=("$CB/$c"); done
7z x -y -o"$TMP" "$IOS/rootfs.dmg" "${want[@]}" "$CSD" \
	'System/Library/LaunchDaemons/com.apple.CommCenter*.plist' \
	System/Library/LaunchDaemons/com.apple.telephonyutilities.callservicesd.plist > /dev/null
mkdir -p "$STAGE/carrier"
cp -a "$TMP/$CB" "$STAGE/carrier/iPhone"
rm -f "$STAGE"/carrier/iPhone/Default.bundle/*.caf
find "$STAGE/carrier" -xtype l -delete          # (links to bundles that were not chosen)
install -m 755 "$TMP/$CSD" "$STAGE/bin/callservicesd"

echo "stage-cc.sh: the baseband firmware's directory (init mounts /preboot and /usrlocal)"
HASH=726564776F6F64$(printf '%082d' 0)         # "redwood", as the kernel's boot manifest hash says
LOWER=$(echo "$HASH" | tr A-F a-f)
MAV=usr/local/standalone/firmware/Baseband/Mav17
mkdir -p "$STAGE/preboot/$HASH/$MAV" "$STAGE/usrlocal/standalone/firmware/Baseband"
ln -sfn "$HASH" "$STAGE/preboot/$LOWER"
ln -sfn "/private/preboot/$HASH/$MAV" "$STAGE/usrlocal/standalone/firmware/Baseband/Mav17"

python3 - "$TMP/System/Library/LaunchDaemons" "$STAGE" "$STAGE/preboot/$HASH/$MAV" "$FW"/Mav17-*.bbfw <<'PY'
import glob, os, plistlib, sys, zipfile
jobs, stage, mav, bbfw = sys.argv[1:5]
with zipfile.ZipFile(bbfw) as z:
    for info in z.infolist():
        with z.open(info) as src, open(os.path.join(mav, os.path.basename(info.filename)), 'wb') as out:
            out.write(src.read(65536) if info.filename == 'qdsp6sw.mbn' else src.read())

daemons = os.path.join(stage, 'LaunchDaemons')
support = '/System/Library/Frameworks/CoreTelephony.framework/Support/'

def save(label, job):
    with open(os.path.join(daemons, label + '.plist'), 'wb') as f:
        plistlib.dump(job, f)

def logged(job, name):
    job.setdefault('EnvironmentVariables', {})['OS_ACTIVITY_DT_MODE'] = 'YES'
    job['StandardErrorPath'] = '/var/tmp/%s.log' % name

for name in ('CommCenter', 'CommCenterMobileHelper', 'CommCenterRootHelper'):
    job = plistlib.load(open(os.path.join(jobs, 'com.apple.%s.plist' % name), 'rb'))
    job['ProgramArguments'] = [support + name]
    job.pop('Program', None)
    logged(job, name)
    save('com.apple.' + name, job)
label = 'com.apple.telephonyutilities.callservicesd'
job = plistlib.load(open(os.path.join(jobs, label + '.plist'), 'rb'))
job['ProgramArguments'] = ['/redwood/bin/callservicesd']
job.pop('Program', None)
job['EnablePressuredExit'] = job['EnableTransactions'] = False
logged(job, 'callservicesd')
save(label, job)
for name in ('WirelessRadioManager', 'abm-helper', 'imagent'):
    path = os.path.join(daemons, 'com.apple.%s.plist' % name)
    if os.path.exists(path):
        job = plistlib.load(open(path, 'rb'))
        logged(job, name)
        save('com.apple.' + name, job)
PY
chmod -R u+rwX,go+rX "$STAGE/preboot" "$STAGE/usrlocal" "$STAGE/carrier"
rm -f "$STAGE"/LaunchDaemons/com.hakios.{cell,telephony}.plist

# The ringtones and the vibration's timing are files of the system that the small image has not got. All of them are
# 18 MB and the boot image has room for 4: the defaults (Opening, Reflection) and the small ones. RINGTONES="Name ..." for others.
echo "stage-cc.sh: ringtones"
7z x -y -o"$TMP" "$IOS/rootfs.dmg" 'Library/Ringtones/*.m4r' > /dev/null
mkdir -p "$STAGE/ringtones"
if [ -n "${RINGTONES:-}" ]; then
	for t in $RINGTONES; do cp "$TMP/Library/Ringtones/$t.m4r" "$STAGE/ringtones/"; done
else
	find "$TMP/Library/Ringtones" -name '*.m4r' -size -200k -exec cp {} "$STAGE/ringtones/" \;
fi
# (Opening is the one iOS plays for a call here: without it a call neither rings nor vibrates)
cp "$TMP/Library/Ringtones/"{Opening,Reflection}.m4r "$STAGE/ringtones/"
chmod -R u+rwX,go+rX "$STAGE/ringtones"

echo "stage-cc.sh: the call screen's Speaker button"
xnu-clang -arch arm64 -isysroot "${SDK:-$HOME/theos/sdks/iPhoneOS16.5.sdk}" -O1 -fobjc-arc -dynamiclib -Isrc \
	-framework Foundation -framework UIKit -install_name /redwood/lib/libhakios.call-route.dylib \
	-o "$STAGE/lib/libhakios.call-route.dylib" src/inject_call_route.m
grep -q call-route "$STAGE/etc/inject.conf" ||
	echo '/redwood/lib/libhakios.call-route.dylib InCallService' >> "$STAGE/etc/inject.conf"

echo "stage-cc.sh: the call audio program"
xnu-clang -arch arm64 -isysroot "${SDK:-$HOME/theos/sdks/iPhoneOS16.5.sdk}" -O2 -fobjc-arc -Isrc \
	-I"$EVS/lib_com" -I"$EVS/lib_dec" -I"$EVS/lib_enc" -framework CoreFoundation -framework Foundation \
	-framework AudioToolbox -framework AVFoundation -lobjc -lm -o obj/imsrtp_daemon src/imsrtp_daemon.m "$EVS/libevs.a"
llvm-strip obj/imsrtp_daemon
install -m 755 obj/imsrtp_daemon "$STAGE/bin/imsrtp_daemon"
grep -q imsrtp_daemon "$STAGE/etc/rc.jobs" || echo '/redwood/bin/imsrtp_daemon -d' >> "$STAGE/etc/rc.jobs"
# (launchd does not start a job whose file others than its owner may write, and says nothing of it here)
chmod -R go-w "$STAGE"
echo "stage-cc.sh: $STAGE is ready"
