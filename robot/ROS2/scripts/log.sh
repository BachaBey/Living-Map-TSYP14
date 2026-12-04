#!/usr/bin/env bash
# Show lines of a launch log (/tmp/<name>.log) matching a pattern, colour codes removed.
# Usage inside the container: /ws/scripts/log.sh writer_explore 'frontier_explorer|ERROR' [lines]
name="$1"; pattern="${2:-.}"; lines="${3:-20}"
sed -e 's/\x1b\[[0-9;]*m//g' "/tmp/$name.log" | grep -E "$pattern" | grep -v 'Failed to get scan' | cut -c1-180 | tail -n "$lines"
