#!/usr/bin/env bash
# Downloads the public, pinned models into $VLA_DATA and checks the fine-tuned detector weights.
#   setup/get_models.sh           download Florence-2-base (into $HF_HOME) and the YOLO-World base weights
#   setup/get_models.sh --check   download nothing: check the URLs answer and report what is in place
# The fine-tuned detector weights (full_finetune.pt) are not public: see RUN.md "Models".
set -uo pipefail
: "${VLA_DATA:?source setup/env.sh first}"
FLORENCE_REPO=florence-community/Florence-2-base
FLORENCE_REV=00921df66db728a9ceb750f5eca43e5c203a2051
BASE_URL=https://github.com/ultralytics/assets/releases/download/v8.4.0/yolov8s-worldv2.pt
BASE_SHA=9b2c17ab6124a913e9b3a5c170617920d91b0f01111a8479da69f00e2cf27792
FT_SHA=4c00e1c05fe2fcec514ca85b5470400eadd9e3d3546efd94e2dce7d486f6414e
VLM_PY=${VLM_PY:-${VLA_VENV_BRAIN:-$HOME/venvs/vla-vlm-cu126}/bin/python}
BASE_FILE=$VLA_DATA/weights/stock/yolov8s-worldv2.pt
FLORENCE_DIR=$HF_HOME/hub/models--${FLORENCE_REPO/\//--}/snapshots/$FLORENCE_REV
rc=0

if [ "${1:-}" = --check ]; then
  for u in "https://huggingface.co/$FLORENCE_REPO/resolve/$FLORENCE_REV/config.json" "$BASE_URL"; do
    if curl -sfIL --max-time 30 -o /dev/null "$u"; then echo "reachable    $u"; else echo "UNREACHABLE  $u"; rc=1; fi
  done
else
  mkdir -p "$(dirname "$BASE_FILE")"
  echo "Florence-2-base @ $FLORENCE_REV -> $HF_HOME (about 0.5 GB)"
  "$VLM_PY" -I -c "import sys; from huggingface_hub import snapshot_download; print(snapshot_download(sys.argv[1], revision=sys.argv[2]))" \
    "$FLORENCE_REPO" "$FLORENCE_REV" || rc=1
  if [ ! -f "$BASE_FILE" ]; then
    echo "YOLO-World base weights -> $BASE_FILE (26 MB)"
    curl -fL --retry 3 -o "$BASE_FILE.part" "$BASE_URL" && mv "$BASE_FILE.part" "$BASE_FILE" || rc=1
  fi
fi

sha_is() { [ -f "$1" ] && [ "$(sha256sum "$1" | cut -d' ' -f1)" = "$2" ]; }
if [ -f "$FLORENCE_DIR/config.json" ]; then echo "ok       Florence-2-base  $FLORENCE_DIR"; else echo "missing  Florence-2-base  $FLORENCE_DIR"; [ "${1:-}" = --check ] || rc=1; fi
if sha_is "$BASE_FILE" "$BASE_SHA"; then echo "ok       YOLO-World base  $BASE_FILE"; else echo "missing  YOLO-World base  $BASE_FILE (or other sha256)"; [ "${1:-}" = --check ] || rc=1; fi
if sha_is "$VLA_WEIGHTS" "$FT_SHA"; then
  echo "ok       fine-tuned detector  $VLA_WEIGHTS"
else
  echo "MISSING  fine-tuned detector  $VLA_WEIGHTS (sha256 $FT_SHA): not downloadable, see RUN.md \"Models\""
  rc=1
fi
exit $rc
