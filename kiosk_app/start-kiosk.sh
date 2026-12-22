#!/usr/bin/env bash
set -euo pipefail

URL="${GAMELANKU_KIOSK_URL:-http://127.0.0.1:8080}"
PROFILE_DIR="/tmp/gamelanku-chromium"

# Wait for local kiosk backend to become reachable (no internet required).
for _ in $(seq 1 30); do
  if curl -fsS --max-time 1 "${URL}/api/status" >/dev/null 2>&1; then
    break
  fi
  sleep 0.5
done

# Wait quietly until an HDMI or DSI display is attached so headless boots stay idle.
while ! grep -q '^connected$' /sys/class/drm/card*-*/status 2>/dev/null; do
  sleep 2
done

# Give newly plugged LCDs a short window to report their EDID (e.g. when HDMI
# is plugged slightly before USB power) instead of locking to fallback 1024x768.
for _ in $(seq 1 10); do
  for st in /sys/class/drm/card*-HDMI-A-*/status; do
    [ -f "$st" ] || continue
    if [ "$(cat "$st")" = "connected" ] && [ -s "$(dirname "$st")/edid" ]; then
      break 2
    fi
  done
  sleep 0.5
done

# Clean transient profile directory so Chromium never gets stuck on crash banners.
rm -rf "${PROFILE_DIR}"
mkdir -p "${PROFILE_DIR}"

export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
export XDG_SESSION_TYPE="wayland"
export WLR_LIBINPUT_NO_DEVICES="1"
if [ -S "${XDG_RUNTIME_DIR}/bus" ]; then
  export DBUS_SESSION_BUS_ADDRESS="unix:path=${XDG_RUNTIME_DIR}/bus"
fi

# -s allows VT switching (Ctrl+Alt+F2) when a physical keyboard is attached.
exec /usr/bin/cage -s -- /usr/bin/chromium \
  --ozone-platform=wayland \
  --enable-features=UseOzonePlatform \
  --disable-features=Translate,OptimizationHints,MediaRouter,DialMediaRouteProvider,CalculateNativeWinOcclusion,OverscrollHistoryNavigation \
  --kiosk \
  --start-fullscreen \
  --no-first-run \
  --noerrdialogs \
  --disable-infobars \
  --disable-session-crashed-bubble \
  --disable-restore-session-state \
  --disable-sync \
  --disable-background-networking \
  --disable-component-update \
  --disable-default-apps \
  --disable-extensions \
  --disable-pinch \
  --overscroll-history-navigation=0 \
  --touch-events=enabled \
  --password-store=basic \
  --autoplay-policy=no-user-gesture-required \
  --disk-cache-size=33554432 \
  --media-cache-size=16777216 \
  --user-data-dir="${PROFILE_DIR}" \
  "${URL}"
