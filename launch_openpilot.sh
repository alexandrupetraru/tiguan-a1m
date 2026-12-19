#!/usr/bin/env bash

export API_HOST=https://api.konik.ai/
export ATHENA_HOST=wss://athena.konik.ai
export UPLOADER_SKIP_PREFIXES=crash/

exec ./launch_chffrplus.sh
