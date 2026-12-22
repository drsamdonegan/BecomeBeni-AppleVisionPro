#!/bin/sh
# Builds BeniCore, the headset's link engine and the stand-in Beni for this Mac, then checks them
# against each other: beni-link-loopback.sh BUILD_FOLDER [--serve PAIR_FILE]
set -e
root=$(cd "$(dirname "$0")/.." && pwd)
out=$1; shift
mkdir -p "$out"
swiftc -O -enable-testing -parse-as-library -emit-library -static -emit-module -module-name BeniCore \
  -emit-module-path "$out/BeniCore.swiftmodule" -o "$out/libBeniCore.a" "$root"/apple/BeniCore/Sources/BeniCore/*.swift
swiftc -O -parse-as-library -I "$out" -L "$out" -lBeniCore "$root/integration/BeniStandIn.swift" \
  "$root/integration/BeniLinkLoopback.swift" "$root/apple/BeniFPV/FPV/BeniEngine.swift" \
  "$root/apple/BeniFPV/FPV/FPVLog.swift" "$root/apple/BeniFPV/Sources/Voice/VoiceCodec.swift" -o "$out/beni-link"
exec "$out/beni-link" "$root/fixtures/testsrc_640x480_30fps.h265" "$@"
