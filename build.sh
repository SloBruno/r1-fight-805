#!/usr/bin/env bash
# Build the image and export it to a single file for another Ubuntu machine.
set -euo pipefail
cd "$(dirname "$0")"
IMAGE=${R1_IMAGE:-r1-fight-805:latest}
docker build -t "$IMAGE" .
docker save "$IMAGE" | gzip -1 > r1-fight-805-image.tar.gz
sha256sum r1-fight-805-image.tar.gz | tee r1-fight-805-image.tar.gz.sha256
echo "Copie r1-fight-805-image.tar.gz + run.sh para a outra máquina e rode: docker load -i r1-fight-805-image.tar.gz"
