#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
set -euo pipefail
cd "$(dirname "$0")/.."
export LC_ALL=C
{
    sha256sum .dockerignore docker/{Dockerfile,entrypoint.sh,no_shm_profile.xml}
    find terminal_controller -type f -print0 | sort -z | xargs -0 sha256sum
} | sha256sum | cut -d ' ' -f1
