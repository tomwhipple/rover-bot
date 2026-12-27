#!/bin/sh
# The pre-push hook gates the worktree being pushed (tomwhipple/robo-control#244): a real `git push` from a second worktree of a
# temporary repository, with the hooks path absolute (every worktree then runs the main checkout's copy) and relative, through both
# routes: ROVER_GATE's wrapper (the lab server) and `make prepush` (elsewhere). Both are stand-ins, so no gate runs.
set -eu
hook=$(cd "$(dirname "$0")/.." && pwd)/.githooks/pre-push
# Under the pre-push hook an inherited GIT_DIR would make every git here act on the real repository.
for v in $(env | sed -n 's/^\(GIT_[A-Za-z0-9_]*\)=.*/\1/p'); do unset "$v"; done
unset ROVER_GATE
tmp=$(mktemp -d)
tmp=$(cd "$tmp" && pwd -P)
trap 'rm -rf "$tmp"' EXIT
export HOME="$tmp" GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1

mkdir -p "$tmp/bin" "$tmp/main/.githooks"
printf '#!/bin/sh\n{ pwd -P; echo "$*"; env | grep "^GIT_DIR=" || true; } > "%s/record"\n' "$tmp" > "$tmp/bin/gate"
printf '#!/bin/sh\necho elsewhere\n' > "$tmp/bin/hostname"
cp "$tmp/bin/gate" "$tmp/bin/make"
chmod +x "$tmp/bin/gate" "$tmp/bin/hostname" "$tmp/bin/make"
PATH="$tmp/bin:$PATH"

git init -q --bare "$tmp/remote.git"
git init -q -b main "$tmp/main"
cp "$hook" "$tmp/main/.githooks/pre-push"
cd "$tmp/main"
git add .githooks
git -c user.name=t -c user.email=t@example.invalid commit -q -m hook
git worktree add -q -b second "$tmp/second"

fail=0
n=0
for path in "$tmp/main/.githooks" .githooks; do
  git -C "$tmp/main" config core.hooksPath "$path"
  for route in wrapper make; do
    n=$((n + 1))
    rm -f "$tmp/record"
    if [ $route = wrapper ]; then
      want="$tmp/second
-C $tmp/second prepush"
      (cd "$tmp/second" && ROVER_GATE="$tmp/bin/gate" git push -q "$tmp/remote.git" "second:refs/heads/t$n") > "$tmp/out" 2>&1 || cat "$tmp/out" >&2
    else
      want="$tmp/second
prepush"
      (cd "$tmp/second" && git push -q "$tmp/remote.git" "second:refs/heads/t$n") > "$tmp/out" 2>&1 || cat "$tmp/out" >&2
    fi
    got=$(cat "$tmp/record" 2>/dev/null || echo "no gate ran")
    if [ "$got" != "$want" ]; then
      echo "FAIL: hooks path $path, $route: got [$got], want [$want]" >&2
      fail=1
    fi
  done
done
[ $fail = 0 ] && echo "test_prepush_hook: ok"
exit $fail
