#!/usr/bin/env bash
# Install bootloader + firmware + config page on ESCs over SWD, one board at a time.
# Plug a board, answer the prompts, unplug when told. Every board is logged to esc_boards.csv.
set -u
cd "$(dirname "$0")/.."
LOG=esc_boards.csv
[ -f "$LOG" ] || echo "date,uid,stlink,robot,motor_id,term,note" > "$LOG"

links() { ls /dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_* 2>/dev/null; }
count() { links | wc -l; }

echo "building bootloader and firmware..."
make -s bootloader firmware > /dev/null || { echo "build failed"; exit 1; }

install_one() {
    local link stl tmp uid uid0 prev robot id term a last
    link=$(links)
    stl=${link##*STLink_}; stl=${stl%-if*}
    tmp=$(mktemp -d)

    st-flash read "$tmp/uid.bin" 0x1FFF7590 12 > /dev/null 2>&1 || { echo "FAIL: can't read the MCU over SWD"; return 1; }
    set -- $(od -An -tx4 "$tmp/uid.bin" | tr a-f A-F)
    uid="$1-$2-$3"; uid0=$1
    echo "board: uid $uid, ST-LINK $stl"

    prev=$(awk -F, -v u="$uid0" 'NR > 1 && substr($2, 1, 8) == u' "$LOG" | tail -1)
    if [ -n "$prev" ]; then
        echo "already logged: $prev"
        read -rp "flash it again? [y/N] " a
        case $a in y*|Y*) ;; *) return 0 ;; esac
    fi

    # default: next motor of the last logged robot, or motor 0 of the next robot
    last=$(tail -1 "$LOG")
    robot=$(echo "$last" | cut -d, -f4); id=$(echo "$last" | cut -d, -f5)
    if [[ $id =~ ^[0-9]+$ ]] && [ "$id" -lt 3 ]; then id=$((id + 1))
    else id=0; [[ $robot =~ ^[0-9]+$ ]] && robot=$((robot + 1)); fi

    read -rp "robot [$robot]: " a; robot=${a:-$robot}
    while :; do
        read -rp "motor id 0-62 [$id]: " a; a=${a:-$id}
        [[ $a =~ ^[0-9]+$ ]] && [ "$a" -le 62 ] && { id=$a; break; }
    done
    [ "$id" = 0 ] && term=y || term=n
    read -rp "120R termination on? [$term] " a; a=${a:-$term}
    case $a in y*|Y*) term=1 ;; *) term=0 ;; esac

    echo "installing as motor $id (term=$term)..."
    if ! make install-esc ID="$id" TERM="$term" > "$tmp/install.log" 2>&1; then
        tail -15 "$tmp/install.log"; echo "FAIL: install, full log in $tmp/install.log"; return 1
    fi

    # the app has no serial port: booted = program counter in the app (flash, or its RAM code)
    st-flash reset > /dev/null 2>&1; sleep 1
    local note="" pc; pc=$(make -s pc)
    if [ -z "$pc" ] || ! { (( pc >= 0x08002000 && pc < 0x0801F000 )) || (( pc >= 0x20000000 && pc < 0x20008000 )); }; then
        echo "FAIL: app not running (pc ${pc:-?})"; return 1
    fi

    echo "$(date +%F),$uid,$stl,$robot,$id,$term,$note" >> "$LOG"
    echo "OK: robot $robot motor $id term=$term, protected, booted (calibrate the encoder on the robot: tools/esc.py -m $id cal)"
}

while :; do
    echo; echo "plug in the next ESC (Ctrl-C to quit)"
    until [ "$(count)" -ge 1 ]; do sleep 0.5; done
    [ "$(count)" -gt 1 ] && echo "more than one ST-LINK attached, leave only one"
    until [ "$(count)" -eq 1 ]; do sleep 0.5; done
    sleep 1
    install_one
    echo "unplug the board"
    until [ "$(count)" -eq 0 ]; do sleep 0.5; done
done
