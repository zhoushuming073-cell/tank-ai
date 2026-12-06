#!/usr/bin/env bash
set -euo pipefail
root=$(git rev-parse --show-toplevel)
bench=$(mktemp -d)
trap 'rm -r "$bench"' EXIT
cd "$root"
mkdir "$bench/tests"
for spec in first:948b63a prior:13827bb; do
    git show "${spec#*:}:src/bots/gpt-6-codex.rs" >"$bench/tests/${spec%:*}.inc"
done
pr=579e28e97c969a336c1d1e3df75e9b32c75b93e0
if ! git cat-file -e "$pr^{commit}" 2>/dev/null; then
    git fetch origin "$pr"
fi
git show "$pr:src/bots/gpt_6_2.rs" >"$bench/tests/rival.inc"
cat >"$bench/Cargo.toml" <<EOF
[package]
name = "codex-match-bench"
version = "0.1.0"
edition = "2021"
[dependencies]
tank-ai = { path = "$root" }
kf_engine = { path = "$root/killfield/engine" }
EOF
cp tests/support/gpt_6_codex_matches.rs "$bench/tests/matches.rs"
export CODEX_BOT_SOURCE="$root/src/bots/gpt-6-codex.rs"
cargo test --quiet --release --manifest-path "$bench/Cargo.toml" --test matches -- --exact "${1:-benchmark}" --nocapture
