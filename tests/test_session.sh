#!/bin/sh
# Tests scripts/kdc-session.sh with stand-ins for the Kindle's UI processes.
set -eu
script=${1:-$(dirname "$0")/../scripts/kdc-session.sh}
dir=$(mktemp -d)
sleep 60 & a=$!
sleep 60 & b=$!
trap 'kill -9 $a $b 2>/dev/null; rm -rf "$dir"' EXIT

mkdir "$dir/bin"
printf '#!/bin/sh\n[ "$1" = cvm ] && echo %s\n[ "$1" = awesome ] && echo %s\nexit 0\n' $a $b > "$dir/bin/pidof"
printf '#!/bin/sh\nexit 0\n' > "$dir/bin/lipc-set-prop"
chmod +x "$dir/bin/"*
PATH=$dir/bin:$PATH
export PATH KDC_STATE="$dir/state" KDC_BOOT_ID_FILE="$dir/boot_id"
echo boot-1 > "$dir/boot_id"

run() { sh "$script" "$1" > "$dir/out"; }
said() { grep -q "$1" "$dir/out" || fail "expected '$1', got: $(cat "$dir/out")"; }
fail() { echo "session: FAIL: $*"; exit 1; }
# Both processes in state $1: T (stopped) or S (sleeping)
state() {
	for p in $a $b; do
		i=0
		until [ "$(awk '/^State/ { print $2 }' /proc/$p/status)" = "$1" ]; do
			i=$((i + 1)); [ $i -lt 20 ] || fail "$2: process not in state $1"
			sleep 0.05
		done
	done
}

run pause;  said paused;           state T "pause"
run pause;  said "already paused"; state T "second pause"
run resume; said resumed;          state S "resume"
[ ! -e "$KDC_STATE/paused.pids" ] || fail "list left after resume"

# The Kindle froze while paused and was restarted
run pause
kill -CONT $a $b; state S "restart"
echo boot-2 > "$dir/boot_id"
run pause;  said dropping; said "paused $a $b"; state T "pause after a restart"
run resume; state S "resume after a restart"

# A list written by a version that did not note the boot
mkdir -p "$KDC_STATE"; echo 999999 > "$KDC_STATE/paused.pids"
run pause;  said dropping; state T "pause with an old list"
run resume; state S "resume with an old list"

# A restart, then only resume
run pause; kill -CONT $a $b; echo boot-3 > "$dir/boot_id"
run resume; said resumed; state S "only resume"
[ ! -e "$KDC_STATE/paused.pids" ] || fail "old list left"
echo "session: all tests passed"
