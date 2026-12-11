#!/usr/bin/env bash
# HMI 실행: 어느 폴더에서 실행해도 된다.   ./hmi.sh
cd "$(dirname "$(realpath "$0")")" && exec python3 main.py "$@"
