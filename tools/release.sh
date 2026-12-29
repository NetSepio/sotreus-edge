#!/bin/sh
# Builds the signed release firmware into build-release/.
#
#   tools/release.sh                              uses release_signing_key.pem
#   EDGE_SIGNING_KEY=/path/key.pem tools/release.sh
#
# Make the key once, and keep a backup somewhere safe and private:
#   espsecure generate-signing-key --version 2 --scheme rsa3072 release_signing_key.pem
# An Edge running signed firmware takes updates over Wi-Fi only from this key. If the
# key is lost, every such Edge has to be updated over USB.
set -eu
cd "$(dirname "$0")/.."

KEY=${EDGE_SIGNING_KEY:-release_signing_key.pem}
if [ ! -f "$KEY" ]; then
    echo "No signing key at $KEY. See the top of tools/release.sh." >&2
    exit 1
fi
KEY=$(cd "$(dirname "$KEY")" && pwd)/$(basename "$KEY")
[ -n "${IDF_PATH:-}" ] || { echo "Activate ESP-IDF v6.0.1 first." >&2; exit 1; }

OUT=build-release
mkdir -p "$OUT"
rm -f "$OUT/sdkconfig" # generated; made again from the files below
printf 'CONFIG_SECURE_BOOT_SIGNING_KEY="%s"\n' "$KEY" > "$OUT/signing.defaults"
python "$IDF_PATH/tools/idf.py" -B "$OUT" -D SDKCONFIG="$OUT/sdkconfig" \
    -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.release;$OUT/signing.defaults" build

python -m espsecure verify-signature --version 2 --keyfile "$KEY" "$OUT/sotreus-edge.bin"
python3 tools/check_image.py --signed "$OUT/sotreus-edge.bin"
