#!/bin/bash
# print.sh IN.html OUT.pdf : prints a page to PDF with headless Chrome: its own profile, no network, no window.
PROFILE="${TMPDIR:-/tmp}/scan3d-guide-chrome"
NONET=""
if unshare -rn true 2>/dev/null; then NONET="unshare -rn"; fi
env -u DISPLAY -u WAYLAND_DISPLAY $NONET google-chrome --headless=new --no-sandbox --disable-gpu --user-data-dir="$PROFILE" \
  --no-first-run --no-default-browser-check --disable-extensions --disable-sync --disable-background-networking --disable-component-update \
  --allow-file-access-from-files --no-pdf-header-footer --print-to-pdf="$2" "file://$1" 2>&1 | grep -v -E "dbus|Fontconfig|bus.cc|sandbox|GPU|gpu|ERROR:.*(proxy|network|net_)" | head -5
