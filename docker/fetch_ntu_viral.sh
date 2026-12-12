#!/bin/bash
# Download one NTU-VIRAL sequence (Hugging Face mirror listed on ntu-aris.github.io/ntu_viral_dataset)
# usage: fetch_ntu_viral.sh <dest_dir> [seq=eee_03]   (eee_03.zip is 2.0 GB, the smallest sequence)
set -e
DEST=${1:-/data}; SEQ=${2:-eee_03}
mkdir -p "$DEST"; cd "$DEST"
if ls "$DEST"/$SEQ*.bag >/dev/null 2>&1 || ls "$DEST"/$SEQ/*.bag >/dev/null 2>&1; then echo "[fetch] $SEQ already present"; exit 0; fi
URL="https://huggingface.co/datasets/Yuan-Shenghai/NTU-VIRAL-DATASET/resolve/main/sequences/${SEQ}.zip?download=true"
echo "[fetch] downloading $URL"
curl -fL --retry 5 -C - -o "${SEQ}.zip" "$URL"
unzip -o "${SEQ}.zip" && rm -f "${SEQ}.zip"
find "$DEST" -name "*.bag" | head
