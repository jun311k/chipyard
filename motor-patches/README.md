# Motor development submodule changes

These patches preserve the local source and configuration changes without changing upstream submodule pointers. A clone alone does not apply them. Initialize the submodules listed in manifest at their recorded revisions first. Run this from a fresh Chipyard checkout in Bash.

```bash
set -e
p="$PWD/motor-patches"
for action in check apply; do
  while read -r repo base patch; do
    test "$(git -C "$repo" rev-parse HEAD)" = "$base"
    if [ "$action" = check ]; then
      git -C "$repo" apply --check "$p/$patch"
    else
      git -C "$repo" apply "$p/$patch"
    fi
  done < "$p/manifest"
done
```

The Ara typedef symlink and Buildroot local.mk refer to /home/esca/chipyard. Adjust those paths after applying if the checkout moves. Supply the Ara dependencies and fakeroot 1.31 separately. The nested Ara checkout used a6436df6ad4011c77b5b40e0432acdbf4668639f with working files matching the pinned cbab076 tree apart from the LLVM gitlink. Downloaded dependencies, SD images and compiled artifacts are excluded.
