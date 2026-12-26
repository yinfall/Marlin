#!/bin/bash
set -eu
screen=$(realpath "${1:?supply screen repository path}")
cd "$(dirname "$0")/../../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir "$tmp/files"
# Optional native LVGL UI with a memory framebuffer. Keep host and ARM libraries separate.
if [ -n "${LVGL_SOURCE:-}" ]; then
  cp "$screen"/apps/marlin/{main.c,file_list.h,han14.h,han14.dat,test_offline.c,test_display.c,web_server.c,web_server.h,web_html.h,build_lvgl.sh,lv_conf.h} "$tmp/"
  ln -s "$(realpath "$LVGL_SOURCE")" "$tmp/lvgl-v9.2.2"
  (
    cd "$tmp"
    LVGL_CC=gcc LVGL_AR=ar BUILD_DIR="$tmp" bash build_lvgl.sh
    gcc -Wall -Wextra -Werror -DLV_CONF_INCLUDE_SIMPLE -I. -Ithird_party/lvgl \
      test_offline.c test_display.c third_party/lvgl/liblvgl.a -lm -lpthread -o offline-ui
    ./offline-ui
    gcc -Wall -Wextra -Werror -DLV_CONF_INCLUDE_SIMPLE -I. -Ithird_party/lvgl \
      main.c test_display.c web_server.c third_party/lvgl/liblvgl.a -lm -lpthread -o test-ui
  )
  export MARLIN_WEB_PORT=0
  export MARLIN_TEST_UI="$tmp/test-ui"
fi
gcc -std=gnu11 -D_FILE_OFFSET_BITS=64 -Wall -Wextra -Werror -O2 "$screen/apps/virtual-storage/server.c" -o "$tmp/server"
g++ -std=gnu++11 -Wall -Wextra -Werror -fsanitize=address,undefined -I. \
  buildroot/tests/virtual-storage/loopback.cpp Marlin/src/libs/crc16.cpp -lutil -o "$tmp/test"
"$tmp/test" "$tmp/server" "$tmp/files"
