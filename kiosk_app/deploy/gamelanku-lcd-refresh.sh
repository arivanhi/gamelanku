#!/usr/bin/env bash
# Re-probe HDMI EDID when the 7-inch LCD touch USB controller attaches (covers
# plugging HDMI before USB power) and restart kiosk only if resolution changed.
set -euo pipefail

sleep 1.2
CHANGED=0
for st in /sys/class/drm/card*-HDMI-A-*/status; do
  [ -f "$st" ] || continue
  dir="$(dirname "$st")"
  if [ "$(cat "$st")" = "connected" ]; then
    before="$(head -n1 "$dir/modes" 2>/dev/null || true)"
    echo detect > "$st" 2>/dev/null || true
    sleep 0.5
    after="$(head -n1 "$dir/modes" 2>/dev/null || true)"
    if [ -n "$after" ] && [ "$after" != "$before" ]; then
      CHANGED=1
    fi
  fi
done

if [ "$CHANGED" -eq 1 ] && systemctl is-active --quiet gamelanku-kiosk.service; then
  systemctl restart --no-block gamelanku-kiosk.service
fi
