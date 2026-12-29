#!/bin/bash
set -e
source "$(dirname "$0")/env.sh"
/usr/bin/python3 verify.py cad_teb 2 1
/usr/bin/python3 verify.py pose
