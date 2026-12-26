#!/bin/bash
# Build Linux 7.0.14 ath10k (for Qualcomm WCN3990 SNOC on SDM660 / Xiaomi Mi A2)
# against the shared FreeBSD 15.1 LinuxKPI + wifi/lx layer.
#
# Reuses the Linux 7.0.14 and FreeBSD 15.1 archives cached by tools/mk-ath11k.sh
# in xnu-deps/build/ath11k/ and outputs xnu-deps/build/ath10k/out/ath10k.o.
set -e
ROOT=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
B11=$ROOT/xnu-deps/build/ath11k
B=$ROOT/xnu-deps/build/ath10k
W=$ROOT/wifi/lx
W10=$ROOT/wifi/lx-ath10k
ATH=drivers/net/wireless/ath
VERSION=7.0.14

# Ensure FreeBSD LinuxKPI + Linux archive are prepared
[ -d "$B11/freebsd/sys" ] && [ -d "$B11/gen" ] && [ -f "$B11/linux-$VERSION.tar.xz" ] || "$ROOT/tools/mk-ath11k.sh"

mkdir -p "$B/src" "$B/obj" "$B/out"
if [ "$(cat "$B/src/.release" 2>/dev/null)" != "$VERSION" ]; then
	rm -rf "$B/src/ath10k"
	tar xJf "$B11/linux-$VERSION.tar.xz" -C "$B/src" --strip-components=5 \
		linux-$VERSION/$ATH/ath10k \
		linux-$VERSION/$ATH/ath.h \
		linux-$VERSION/$ATH/regd.h \
		linux-$VERSION/$ATH/dfs_pattern_detector.h \
		linux-$VERSION/$ATH/spectral_common.h
	echo "$VERSION" > "$B/src/.release"
fi

S=$B11/freebsd/sys
DRIVER="core hw ce htc htt htt_rx htt_tx txrx wmi wmi-tlv mac p2p bmi swap"
LX_SHARED="lx_base lx_80211 lx_wpa"
CC="clang -target arm64-apple-ios16.5"
LD=$ROOT/xnu-deps/host/bin/ld64
CFLAGS="-mkernel -mgeneral-regs-only -fno-builtin -fno-common -ffreestanding -fno-strict-aliasing
	-funsigned-char -nostdinc -std=gnu17 -O2 -g -w
	-D__FreeBSD__=15 -D_KERNEL -DKLD_MODULE -DHAVE_KERNEL_OPTION_HEADERS -include opt_global.h
	-I$W10/include -I$W/include -I$B11/gen -I$S -I$S/contrib/ck/include
	-I$S/compat/linuxkpi/common/include -I$S/compat/linuxkpi/dummy/include
	-include $S/compat/linuxkpi/common/include/linux/kconfig.h -DLINUXKPI_VERSION=70000"
DFLAGS="-I$B/src/ath10k -I$B/src -include $W10/include/lx_ath10k_prelude.h -DCONFIG_ATH10K_SNOC
	-DKBUILD_MODNAME=\"ath10k\""

source "$ROOT/xnu-env.sh"
for h in lx qmi; do
	[ -f "$XNU_SRC/bsd/sys/hakios.$h.h" ] || { echo "mk-ath10k.sh: missing bsd/sys/hakios.$h.h" >&2; exit 1; }
done
DFLAGS="$DFLAGS -DLX_HAKIOS_LX_H=\"$XNU_SRC/bsd/sys/hakios.lx.h\" -DLX_HAKIOS_QMI_H=\"$XNU_SRC/bsd/sys/hakios.qmi.h\""

cd "$B"
rm -f obj/*.err
compile() {
	local src=$1 obj=$2
	shift 2
	if [ -f "$obj" ] && [ -f "$obj.d" ] && [ -z "$(find $(sed -e 's/^[^:]*://' -e 's/\\$//' "$obj.d") "$0" -newer "$obj" 2>/dev/null | head -1)" ]; then
		return
	fi
	$CC $CFLAGS "$@" -MMD -MF "$obj.d" -c "$src" -o "$obj" 2> "$obj.err" || rm -f "$obj"
}

for f in $DRIVER; do compile src/ath10k/$f.c obj/ath10k_$f.o $DFLAGS -Dlinuxkpi_ieee80211_rx=ath10k_lx_rx & done
for f in $LX_SHARED; do compile "$W/src/$f.c" obj/lx_$f.o $DFLAGS -I"$W/src" & done
compile "$W10/src/lx_bus_ath10k.c" obj/lx_bus_ath10k.o $DFLAGS -I"$W/src" &
wait

bad=
for f in obj/*.err; do
	[ -s "$f" ] && [ ! -f "${f%.err}" ] && { echo "--- $(basename "$f" .o.err)"; grep -m8 -A3 "error:" "$f"; bad=1; }
done
[ -z "$bad" ] || exit 1

OBJECTS=$(for f in $DRIVER; do echo obj/ath10k_$f.o; done; for f in $LX_SHARED; do echo obj/lx_$f.o; done; echo obj/lx_bus_ath10k.o)
KERNEL="memcmp memcpy memmove memset strcmp strncmp strlen strchr strrchr strlcpy strlcat bzero
	snprintf vsnprintf __stack_chk_fail __stack_chk_guard"
$LD -r -arch arm64 $OBJECTS -o out/all.o 2> out/ld.err || { cat out/ld.err; exit 1; }
llvm-nm -u --format=just-symbols out/all.o | sed 's/^_//' | sort > out/undefined.txt
: > out/stubs.txt
: > out/stubs.s
missing=
for s in $(cat out/undefined.txt); do
	case " $(echo $KERNEL) " in *" $s "*) continue ;; esac
	case $s in
	lx_os_*|qmi_*|hakios_qmi_*|section\$*) continue ;;
	ath10k_*|__ath10k_*) ;;
	*) echo "mk-ath10k.sh: nothing defines $s" >&2; missing=1; continue ;;
	esac
	echo $s >> out/stubs.txt
	printf '\t.globl _%s\n_%s:\n\tadrp x0, 1f@PAGE\n\tadd x0, x0, 1f@PAGEOFF\n\tb _lx_stub\n\t.cstring\n1:\t.asciz "%s"\n\t.text\n\t.p2align 2\n' \
		$s $s $s >> out/stubs.s
done
[ -z "$missing" ] || exit 1
$CC -c out/stubs.s -o out/stubs.o
printf '_lx_prepare\n_lx_start\n_lx_stop\n_lx_transmit\n' > out/exported.txt
$LD -r -arch arm64 -exported_symbols_list out/exported.txt out/all.o out/stubs.o -o out/ath10k.o 2> out/ld.err ||
	{ cat out/ld.err; exit 1; }
rm -f out/all.o
echo "mk-ath10k.sh: out/ath10k.o: $(llvm-size out/ath10k.o | awk 'NR == 2 { print $1 + $2 }') bytes of code and data from" \
	"$(echo $DRIVER | wc -w) of the driver's files; $(wc -l < out/stubs.txt) stubs; asks the kernel for" \
	"$(llvm-nm -u --format=just-symbols out/ath10k.o | grep -vc 'section\$') names"
