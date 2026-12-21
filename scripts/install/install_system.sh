#!/usr/bin/env bash
# System configuration of the Husky OBC for the capture toolchain. Idempotent:
# every item is checked first and only changed when it differs.
#
#   sudo install_system.sh            apply (asks once; backs up what it changes)
#   sudo install_system.sh --check    report what differs, change nothing
#   sudo bash /root/husky_backups/install_<ts>/undo.sh    revert one apply run
#
# Items (the reasons for each one are in docs/):
#   units      systemd units of this repo linked in /etc/systemd/system and enabled
#              (cameras, autonomy and rosbags only linked: they are started on demand), incl. the
#              hourly ROS log cleanup timer; stock linuxptp ptp4l/phc2sys masked
#              (they would start a second ptp4l)
#   journald   size and rate limits (config/journald/husky.conf)
#   dhcpcd     leaves the sensor NICs to NetworkManager (denyinterfaces enp1s0 enp2s0)
#   enp2s0     NetworkManager static 169.254.123.145/16 (Ouster UDP destination)
#   nic-prio   enp1s0 and enp2s0 take their own NetworkManager connection at boot, never a generic one
#   nm-hook    dispatcher hook that keeps the Ouster /32 route after link flaps;
#              removes the obsolete 99-remove-linklocal-enp1s0 hook
#   sudoers    husky_manager web manager rules (validated with visudo)
#   chrony     GNSS SOCK refclock (/run/chrony.ttyS0.sock) included in chrony.conf
#   ouster     static IP (link-local can change at a cold boot) and phase lock:
#              sweep crosses the camera FOV centre at phase 0 of each
#              100 ms (the offset depends on the camera FOV crop, docs/time_base.md)
set -uo pipefail
REPO=/home/administrator/eeha/test_utils
HM=/home/administrator/husky_noetic_ws/src/husky_manager
UNIT_DIR=$REPO/systemctl_services
# names without a suffix are .service units
ENABLED_UNITS="roscore husky_base sensors localization nic_tuning ptp_phc2sys ptp_cameras_lidar husky_web_manager multispectral_gui fisheye_gui nav_gui slam husky_log_cleanup.timer"
LINKED_UNITS="multispectral_cameras fisheye_cameras autonomy record_bag@ phone_wifi@ husky_log_cleanup.service"
MASKED_UNITS="ptp4l phc2sys"
SUDOERS_SRC=$HM/src/web_manager/sudoers.d/husky-manager
SUDOERS_DST=/etc/sudoers.d/husky-manager
CHRONY_SRC=$HM/config/chrony/gnss_refclock.conf
CHRONY_DST=/etc/chrony/gnss_refclock.conf
CHRONY_CONF=/etc/chrony/chrony.conf
CHRONY_INCLUDE="include $CHRONY_DST"
HOOK_SRC=$REPO/scripts/system/nm-dispatcher-98-husky-ouster-route
HOOK_DST=/etc/NetworkManager/dispatcher.d/98-husky-ouster-route
JOURNALD_SRC=$REPO/config/journald/husky.conf
JOURNALD_DST=/etc/systemd/journald.conf.d/husky.conf
ENP2S0_ADDR=169.254.123.145/16
NIC_PRIORITY=10            # generic connections have 0
OUSTER=169.254.252.240
PHASE_LOCK_OFFSET=174600   # (100 ms - 51.5 ms scan offset) x 3600 mdeg/ms

MODE=apply
[ "${1:-}" = "--check" ] && MODE=check
[ "$(id -u)" -eq 0 ] || { echo "Run with sudo"; exit 1; }

diffs=0; changed=0; errors=0; BK=""; DAEMON_RELOAD=0
ok()    { printf '  ok      %s\n' "$*"; }
todo()  { printf '  DIFFERS %s\n' "$*"; diffs=$((diffs + 1)); }
did()   { printf '  applied %s\n' "$*"; changed=$((changed + 1)); }
err()   { printf '  ERROR   %s\n' "$*"; errors=$((errors + 1)); }
# Undo steps are collected in apply order and written to undo.sh in reverse
# order (last change undone first) when the script exits.
undo()  { echo "$*" >> "$BK/undo.steps"; }
write_undo() {
    { printf '#!/usr/bin/env bash\n# Undo of %s (generated)\nset -x\n' "$BK"
      [ -f "$BK/undo.steps" ] && tac "$BK/undo.steps"
      [ "$DAEMON_RELOAD" = 1 ] && echo "systemctl daemon-reload"; } > "$BK/undo.sh"
}
# backup FILE before changing it: undo.sh puts it back, or removes it if it
# did not exist. restore FILE does the same now.
backup() {
    if [ -e "$1" ] || [ -L "$1" ]; then cp -a --parents "$1" "$BK/files/"; undo "cp -a '$BK/files$1' '$1'"
    else undo "rm -f '$1'"; fi
}
restore() {
    if [ -e "$BK/files$1" ] || [ -L "$BK/files$1" ]; then cp -a "$BK/files$1" "$1"; else rm -f "$1"; fi
}

if [ "$MODE" = apply ]; then
    echo "Applies the system configuration (only items that differ). Continue? [y/N]"
    read -r ans; [ "${ans:-N}" = y ] || [ "${ans:-N}" = Y ] || { echo "Aborted."; exit 1; }
    BK=/root/husky_backups/install_$(date +%Y%m%d_%H%M%S)
    mkdir -p "$BK/files"
    trap write_undo EXIT
fi

echo "[units]"
for u in $ENABLED_UNITS $LINKED_UNITS; do
    f=$u; [ "${u%.*}" = "$u" ] && f=$u.service
    link=/etc/systemd/system/$f
    if [ "$(readlink "$link" 2>/dev/null)" = "$UNIT_DIR/$f" ]; then ok "$u linked"
    elif [ "$MODE" = check ]; then todo "$u not linked to $UNIT_DIR"
    else backup "$link"; ln -sfn "$UNIT_DIR/$f" "$link"; DAEMON_RELOAD=1; did "$u linked"; fi
done
# links into this repo whose unit no longer exists (renamed/removed units)
for link in /etc/systemd/system/*.service /etc/systemd/system/*.timer; do
    tgt=$(readlink "$link" 2>/dev/null) || continue
    case "$tgt" in "$UNIT_DIR"/*) ;; *) continue ;; esac
    [ -e "$tgt" ] && continue
    u=$(basename "$link")
    if [ "$MODE" = check ]; then todo "$u links to a unit that no longer exists ($tgt)"
    else en=$(systemctl is-enabled "$u" 2>/dev/null || true)
         systemctl disable -q "$u" 2>/dev/null; rm -f "$link"
         [ "$en" = enabled ] && undo "systemctl enable '$u'"; undo "ln -sfn '$tgt' '$link'"
         DAEMON_RELOAD=1; did "removed stale link $u"; fi
done
# The units are links into this repo: a git update that edits a unit leaves
# systemd running its old copy until a daemon-reload.
stale=""
for u in $ENABLED_UNITS $LINKED_UNITS; do
    f=$u; [ "${u%.*}" = "$u" ] && f=$u.service
    # a template (name@.service) has no state of its own: ask for one instance
    [ "$(systemctl show -p NeedDaemonReload --value "${f/@./@on.}" 2>/dev/null)" = yes ] && stale="$stale $f"
done
if [ -z "$stale" ]; then ok "systemd has the current unit files"
elif [ "$MODE" = check ]; then todo "unit files changed on disk, daemon-reload needed:$stale"
else DAEMON_RELOAD=1; did "daemon-reload for changed unit files:$stale"; fi
[ "$DAEMON_RELOAD" = 1 ] && systemctl daemon-reload
for u in $ENABLED_UNITS; do
    if systemctl is-enabled -q "$u" 2>/dev/null; then ok "$u enabled"
    elif [ "$MODE" = check ]; then todo "$u not enabled"
    else systemctl enable -q "$u"; undo "systemctl disable '$u'"; did "$u enabled"; fi
done
for u in $MASKED_UNITS; do
    if [ "$(systemctl is-enabled "$u" 2>/dev/null)" = masked ]; then ok "stock $u masked"
    elif [ "$MODE" = check ]; then todo "stock $u not masked"
    else systemctl stop "$u" 2>/dev/null; systemctl mask -q "$u"; undo "systemctl unmask '$u'"; did "stock $u masked"; fi
done

echo "[journald]"
if cmp -s "$JOURNALD_SRC" "$JOURNALD_DST"; then ok "journald limits installed"
elif [ "$MODE" = check ]; then todo "journald limits missing or different"
else undo "systemctl restart systemd-journald"; backup "$JOURNALD_DST"
     mkdir -p "$(dirname "$JOURNALD_DST")"; install -o root -g root -m 0644 "$JOURNALD_SRC" "$JOURNALD_DST"
     systemctl restart systemd-journald; did "journald limits (journald restarted)"; fi

echo "[dhcpcd]"
if grep -qE '^denyinterfaces .*enp1s0' /etc/dhcpcd.conf && grep -qE '^denyinterfaces .*enp2s0' /etc/dhcpcd.conf; then ok "denyinterfaces enp1s0 enp2s0"
elif [ "$MODE" = check ]; then todo "dhcpcd still manages enp1s0/enp2s0"
else backup /etc/dhcpcd.conf
     printf '\n# husky: enp1s0 (GigE cameras) and enp2s0 (Ouster) are managed by NetworkManager\ndenyinterfaces enp1s0 enp2s0\n' >> /etc/dhcpcd.conf
     did "dhcpcd denyinterfaces (effective next boot)"; fi

# The connection made for a NIC, not the one active on it: that may be a generic one (docs/network.md).
nic_con() {
    local uuid
    for uuid in $(nmcli -g UUID con show); do
        [ "$(nmcli -g connection.interface-name con show "$uuid")" = "$1" ] || continue
        nmcli -g connection.id con show "$uuid"; return
    done
}

echo "[enp2s0]"
con=$(nic_con enp2s0)
cur=$(nmcli -g ipv4.method,ipv4.addresses con show "$con" 2>/dev/null | paste -sd' ')
if [ -z "$con" ]; then
    if [ "$MODE" = check ]; then todo "no NetworkManager connection for enp2s0"
    else err "no NetworkManager connection for enp2s0, address not set (nmcli con add type ethernet con-name enp2s0 ifname enp2s0)"; fi
elif [ "$cur" = "manual $ENP2S0_ADDR" ]; then ok "NM '$con' static $ENP2S0_ADDR"
elif [ "$MODE" = check ]; then todo "NM '$con' is '$cur'"
else m=$(nmcli -g ipv4.method con show "$con"); a=$(nmcli -g ipv4.addresses con show "$con")
     if nmcli con modify "$con" ipv4.method manual ipv4.addresses "$ENP2S0_ADDR" ipv4.never-default yes; then
         undo "nmcli con modify '$con' ipv4.method '${m:-link-local}' ipv4.addresses '$a'"
         did "NM '$con' static $ENP2S0_ADDR (effective next activation)"
     else err "nmcli could not modify '$con'"; fi; fi

echo "[nic-prio]"
for nic in enp1s0 enp2s0; do
    con=$(nic_con "$nic"); p=$(nmcli -g connection.autoconnect-priority con show "$con" 2>/dev/null)
    if [ -z "$con" ]; then
        if [ "$MODE" = check ]; then todo "no NetworkManager connection for $nic"; else err "no NetworkManager connection for $nic"; fi
    elif [ "$p" -ge "$NIC_PRIORITY" ]; then ok "NM '$con' goes first on $nic (priority $p)"
    elif [ "$MODE" = check ]; then todo "NM '$con' has priority $p on $nic: a generic connection can take the NIC at boot"
    elif nmcli con modify "$con" connection.autoconnect-priority "$NIC_PRIORITY"; then
        undo "nmcli con modify '$con' connection.autoconnect-priority '$p'"
        did "NM '$con' goes first on $nic (effective next boot)"
    else err "nmcli could not modify '$con'"; fi
done

echo "[nm-hook]"
if cmp -s "$HOOK_SRC" "$HOOK_DST" && [ "$(stat -c %U%a "$HOOK_DST")" = root755 ]; then ok "dispatcher hook installed"
elif [ "$MODE" = check ]; then todo "dispatcher hook missing or different"
else backup "$HOOK_DST"; install -o root -g root -m 0755 "$HOOK_SRC" "$HOOK_DST"; did "dispatcher hook installed"; fi

# An older hook that deleted a link-local address from enp1s0; dhcpcd no
# longer creates it (denyinterfaces), so it has nothing to do (docs/network.md).
OLD_HOOK=/etc/NetworkManager/dispatcher.d/99-remove-linklocal-enp1s0
if [ ! -e "$OLD_HOOK" ] && [ ! -L "$OLD_HOOK" ]; then ok "obsolete link-local hook absent"
elif [ "$MODE" = check ]; then todo "obsolete hook $OLD_HOOK still installed"
else backup "$OLD_HOOK"; rm -f "$OLD_HOOK"; did "obsolete hook $OLD_HOOK removed"; fi

echo "[sudoers]"
if cmp -s "$SUDOERS_SRC" "$SUDOERS_DST"; then ok "sudoers identical to husky_manager"
elif [ "$MODE" = check ]; then todo "sudoers differs from $SUDOERS_SRC"
elif visudo -cf "$SUDOERS_SRC" >/dev/null; then backup "$SUDOERS_DST"
     install -o root -g root -m 0440 "$SUDOERS_SRC" "$SUDOERS_DST"
     if visudo -c >/dev/null; then did "sudoers installed"
     else restore "$SUDOERS_DST"; err "sudo configuration invalid with the new file: previous state restored"; fi
else err "$SUDOERS_SRC does not validate, not installed"; fi

echo "[chrony]"
if cmp -s "$CHRONY_SRC" "$CHRONY_DST" && grep -qxF "$CHRONY_INCLUDE" "$CHRONY_CONF"; then ok "GNSS refclock included"
elif [ "$MODE" = check ]; then todo "GNSS refclock not installed/included"
else undo "systemctl restart chrony"; backup "$CHRONY_CONF"; backup "$CHRONY_DST"
     install -o root -g root -m 0644 "$CHRONY_SRC" "$CHRONY_DST"
     grep -qxF "$CHRONY_INCLUDE" "$CHRONY_CONF" || printf '\n# GNSS time (husky_manager gnss_time_to_chrony.py)\n%s\n' "$CHRONY_INCLUDE" >> "$CHRONY_CONF"
     systemctl restart chrony; sleep 3
     if systemctl is-active -q chrony; then did "GNSS refclock (chrony restarted)"
     else restore "$CHRONY_CONF"; restore "$CHRONY_DST"; systemctl restart chrony
          err "chrony failed with the GNSS refclock: reverted, NTP restored"; fi; fi

echo "[ouster]"
# Static IP: without it the Ouster takes a link-local address, which can change
# at a cold boot (it did on 2026-11-30), and every configuration expects $OUSTER.
OAPI=/api/v1/system/network/ipv4/override
oip=$OUSTER
if ! curl -s -m 3 -o /dev/null "http://$OUSTER/api/v1/system/network"; then
    # not at its address: look for it on the Ouster NIC (mDNS service _roger._tcp)
    oip=$(timeout 10 avahi-browse -rpt _roger._tcp 2>/dev/null | awk -F';' '$1=="=" && $2=="enp2s0" && $3=="IPv4" {print $8; exit}')
fi
if [ -z "$oip" ]; then echo "  skip    Ouster not found on enp2s0"
else cur=$(curl -s -m 3 "http://$oip$OAPI")
     if [ "$cur" = "\"$OUSTER/16\"" ]; then ok "Ouster static IP $OUSTER/16"
     elif [ "$MODE" = check ]; then todo "Ouster at $oip with IP override $cur (want \"$OUSTER/16\")"
     else if [ "$cur" = null ]; then undo "curl -s -X DELETE http://$OUSTER$OAPI"
          else undo "curl -s -X PUT -H 'Content-Type: application/json' --data '$cur' http://$OUSTER$OAPI"; fi
          curl -s -m 5 -X PUT -H "Content-Type: application/json" --data "\"$OUSTER/16\"" "http://$oip$OAPI" >/dev/null
          for _ in $(seq 1 15); do [ "$(curl -s -m 2 "http://$OUSTER$OAPI")" = "\"$OUSTER/16\"" ] && break; sleep 2; done
          if [ "$(curl -s -m 2 "http://$OUSTER$OAPI")" = "\"$OUSTER/16\"" ]; then did "Ouster static IP $OUSTER/16 (was at $oip, override $cur)"
          else err "Ouster static IP not confirmed at $OUSTER"; fi; fi; fi
ocmd() { exec 3<>"/dev/tcp/$OUSTER/7501" || return 1; echo "$1" >&3; local r; read -r -t 5 r <&3; exec 3<&-; echo "${r//$'\r'/}"; }
if ! timeout 3 bash -c "echo > /dev/tcp/$OUSTER/7501" 2>/dev/null; then echo "  skip    Ouster not reachable"
else en=$(ocmd "get_config_param staged phase_lock_enable"); off=$(ocmd "get_config_param staged phase_lock_offset")
     if [ "$en" = true ] && [ "$off" = "$PHASE_LOCK_OFFSET" ]; then ok "phase lock on, offset $off (saved)"
     elif [ "$MODE" = check ]; then todo "phase lock enable=$en offset=$off (want true $PHASE_LOCK_OFFSET)"
     else undo "for c in 'set_config_param phase_lock_enable $en' 'set_config_param phase_lock_offset $off' reinitialize save_config_params; do exec 3<>/dev/tcp/$OUSTER/7501; echo \"\$c\" >&3; read -r -t 5 _ <&3; exec 3<&-; done"
          replies=""
          for c in "set_config_param phase_lock_enable true" "set_config_param phase_lock_offset $PHASE_LOCK_OFFSET" reinitialize save_config_params; do
              replies="$replies | $c: $(ocmd "$c")"; done
          for _ in 1 2 3 4 5; do  # read back; the API may be busy right after reinitialize
              en=$(ocmd "get_config_param staged phase_lock_enable"); off=$(ocmd "get_config_param staged phase_lock_offset")
              [ "$en" = true ] && [ "$off" = "$PHASE_LOCK_OFFSET" ] && break; sleep 2; done
          if [ "$en" = true ] && [ "$off" = "$PHASE_LOCK_OFFSET" ]; then did "Ouster phase lock offset $PHASE_LOCK_OFFSET (replies$replies)"
          else err "Ouster phase lock reads back enable=$en offset=$off (replies$replies)"; fi; fi; fi

echo
if [ "$MODE" = check ]; then echo "$diffs item(s) differ"; exit $(( diffs > 0 ))
else echo "$changed item(s) applied, $errors error(s). Backup + undo: $BK/undo.sh"
     [ "$changed" -gt 0 ] && echo "Restart affected services or reboot (dhcpcd/NM items apply at next boot)."
     exit $(( errors > 0 )); fi
