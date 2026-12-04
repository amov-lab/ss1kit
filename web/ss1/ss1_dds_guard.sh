#!/bin/bash
# [ss1] ss1-dds-guard: fix the SS1 driver's Fast DDS host id automatically when the network cable is plugged in late.
#
# If the driver (ss_camera.service) starts while eth0 has no link (cable plugged > 60 s after power-on, or the other
# computer still off), Fast DDS gives it a host id from loopback only; processes started later get the eth0 one, see the
# driver as "remote", use UDP instead of shared memory and point clouds stall ~1 s at a time. A driver restart fixes it.
#
# This loop watches eth0's carrier. At start-up and every time the link comes up it waits for the driver, compares the
# host ids (ss1_hostid_check.sh, run as the ROS user) and restarts ss_camera.service on a mismatch - but never while
# FAST-LIVO2 is running (that would break the run; the web page then shows the warning and its restart button).
# Installed root-owned as /usr/local/sbin/ss1_dds_guard.sh, run by ss1-dds-guard.service. Log: journalctl -u ss1-dds-guard
IF=${SS1_IF:-eth0}; ROSUSER=${SS1_ROSUSER:-amov}; CHECK=/usr/local/lib/ss1/ss1_hostid_check.sh
log() { echo "$(date '+%F %T') $*"; }

check_and_fix() {
    # wait for the driver to be up and publishing (up to 3 min: at boot it may still be waiting for the network)
    for i in $(seq 90); do systemctl is-active -q ss_camera.service && break; sleep 2; done
    systemctl is-active -q ss_camera.service || { log "driver not active, skip"; return; }
    for attempt in 1 2 3; do
        sleep 10
        if pgrep -f 'lib/fast_livo/fastlivo_mapping' > /dev/null; then log "FAST-LIVO2 is running: not restarting the driver"; return; fi
        r=$(runuser -u "$ROSUSER" -- "$CHECK"); log "host id check: $r"
        case $r in
            ok*) return ;;
            mismatch*)
                log "restarting ss_camera.service"; systemctl restart ss_camera.service; sleep 20
                log "after restart: $(runuser -u "$ROSUSER" -- "$CHECK")"; return ;;
            *) ;;   # unknown: driver not publishing yet -> try again
        esac
    done
}

prev=0; first=1
log "watching $IF"
while true; do
    cur=$(cat /sys/class/net/$IF/carrier 2>/dev/null || echo 0)
    if [ "$cur" = 1 ] && { [ "$prev" != 1 ] || [ $first = 1 ]; }; then
        [ $first = 1 ] && log "$IF link up at start-up" || log "$IF link came up"
        check_and_fix
    fi
    prev=$cur; first=0
    sleep 2
done
