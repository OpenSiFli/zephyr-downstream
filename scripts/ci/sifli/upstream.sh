#!/usr/bin/env bash
# Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

# Apply a downstream series to one upstream main revision across all shards.
set -euo pipefail

git config --global --add safe.directory "$GITHUB_WORKSPACE"
for revision in "$START" "$END"; do
    [[ $revision =~ ^[0-9a-f]{40}$ ]] || exit 1
    [[ $(git rev-parse --verify "$revision^{commit}") == "$revision" ]] || exit 1
done
[[ $START != "$END" ]] || exit 1
git merge-base --is-ancestor "$START" "$END"
[[ -n $(git for-each-ref --contains="$END" --format='%(refname)' refs/remotes/origin/) ]] || exit 1
if [[ $(git rev-list --count --merges "$START..$END") != 0 ]]; then
    echo '::error::Select a linear range without merge commits.'
    exit 1
fi

git fetch --no-tags https://github.com/zephyrproject-rtos/zephyr.git "${UPSTREAM:-refs/heads/main}"
base=$(git rev-parse --verify 'FETCH_HEAD^{commit}')
[[ -z ${UPSTREAM:-} || $base == "$UPSTREAM" ]] || exit 1
echo "base=$base" >> "$GITHUB_OUTPUT"
echo "Apply $START..$END to zephyrproject-rtos/zephyr@$base" >> "$GITHUB_STEP_SUMMARY"
git worktree add --detach upstream/zephyr "$base"
cd upstream/zephyr
git -c user.name='Zephyr Builder' -c user.email=bot@zephyrproject.org cherry-pick "$START..$END"
echo "Replayed tree $(git rev-parse 'HEAD^{tree}')" >> "$GITHUB_STEP_SUMMARY"

export ZEPHYR_BASE=$PWD
export ZEPHYR_SDK_INSTALL_DIR="/opt/toolchains/zephyr-sdk-$(cat SDK_VERSION)"
test -d "$ZEPHYR_SDK_INSTALL_DIR"
echo "ZEPHYR_BASE=$ZEPHYR_BASE" >> "$GITHUB_ENV"
echo "ZEPHYR_SDK_INSTALL_DIR=$ZEPHYR_SDK_INSTALL_DIR" >> "$GITHUB_ENV"
west init -l .
west config manifest.group-filter -- +ci,+optional,+testing
west update -n -o=--depth=1 > west.update.log
pip install -r scripts/requirements-actions.txt --require-hashes
west packages pip --install
