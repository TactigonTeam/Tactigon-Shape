#!/bin/bash
set -e

SERVICES=("tactigon-shapes")

while [[ $# -gt 0 ]]; do
  case "$1" in
    --voice)
      SERVICES+=("speech")
      shift
      ;;
    --ollama)
      SERVICES+=("ollama")
      shift
      ;;
    --camera)
      SERVICES+=("ros-camera-tracking")
      shift
      ;;
    *)
      echo "Parametro non valido: $1"
      echo "Uso: $0 [--voice] [--ollama] [--camera]"
      exit 1
      ;;
  esac
done

echo "======================================"
echo "  TACTIGON SHAPES — START             "
echo "======================================"

cat .xprofile >> ~/.xprofile
docker compose up --build "${SERVICES[@]}"