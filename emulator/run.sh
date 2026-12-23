#!/bin/sh
# Run the firmware in esp-emu.
#   ./run.sh              ESP32-S31 (build-s31): Mosaico screen, knobs on CH1 and CH2
#   CHIP=esp32 ./run.sh   classic ESP32 (build-esp32): knobs on CH1 and CH2, no screen
#   CHIP=esp32s3 ./run.sh ESP32-S3 (build-s3): knobs on CH1 and CH2, no screen
#   SCPI (Rigol) on 127.0.0.1:5555, emulator control channel on 127.0.0.1:5556.
# Needs: esp-emu on PATH (or ESP_EMU=/path/to/esp-emu), co5300.wasm and
# potentiometer.wasm next to board.json (build them in esp-emulator/examples/parts).
set -e
cd "$(dirname "$0")"
# esp-emu: $ESP_EMU, else PATH, else the usual unpack locations
EMU=${ESP_EMU:-}
if [ -z "$EMU" ]; then
    if command -v esp-emu >/dev/null; then EMU=esp-emu
    else
        for c in "$HOME"/work/ext/s31-emu/esp-emu/esp-emu-*/esp-emu \
                 "$HOME"/play/esp-emulator/target/release/esp-emu; do
            [ -x "$c" ] && EMU=$c
        done
    fi
fi
[ -n "$EMU" ] || { echo "esp-emu not found: put it on PATH or set ESP_EMU=/path/to/esp-emu" >&2; exit 1; }
CHIP=${CHIP:-esp32s31}
case $CHIP in
    esp32s31) BUILD=${BUILD:-../build-s31};   BOARD=${BOARD:-board.json} ;;
    esp32)    BUILD=${BUILD:-../build-esp32}; BOARD=${BOARD:-board-esp32.json} ;;
    esp32s3)  BUILD=${BUILD:-../build-s3};    BOARD=${BOARD:-board-esp32s3.json} ;;
    *) echo "CHIP must be esp32s31, esp32s3 or esp32" >&2; exit 1 ;;
esac
SCPI_PORT=${SCPI_PORT:-5555}
CTL_PORT=${CTL_PORT:-5556}
# Merge bootloader, partition table and app into one flash image when the app is newer
if [ ! -f "$BUILD/merged.bin" ] || [ "$BUILD/sigrok.bin" -nt "$BUILD/merged.bin" ]; then
    if command -v esptool.py >/dev/null; then ESPTOOL=esptool.py
    elif command -v esptool >/dev/null; then ESPTOOL=esptool
    elif ls "$HOME"/.espressif/python_env/*/bin/esptool.py >/dev/null 2>&1; then
        ESPTOOL=$(ls "$HOME"/.espressif/python_env/*/bin/esptool.py | tail -1)
    else echo "esptool not found: source \$IDF_PATH/export.sh first" >&2; exit 1; fi
    ( cd "$BUILD" && $ESPTOOL --chip "$CHIP" merge-bin -o merged.bin @flash_args >/dev/null )
fi
exec "$EMU" --chip "$CHIP" --firmware "$BUILD/merged.bin" \
    --cosim-board "$BOARD" --control-tcp "127.0.0.1:$CTL_PORT" \
    --net "user,hostfwd=tcp:127.0.0.1:$SCPI_PORT-:5555" "$@"
