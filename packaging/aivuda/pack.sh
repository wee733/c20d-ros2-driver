#!/usr/bin/env bash
# Assemble the store layout from the files tracked in this checkout.
set -euo pipefail
adapter=$(cd -- "$(dirname -- "$0")" && pwd)
root=$(cd -- "$adapter/../.." && pwd)
out=${1:-"$root/dist"}
mkdir -p -- "$out"
out=$(cd -- "$out" && pwd)
stage=$(mktemp -d)
archive=$(mktemp -- "$out/.c20d.XXXXXXXX")
trap 'rm -rf -- "$stage"; rm -f -- "$archive"' EXIT

python3 - "$root" "$stage" <<'PY'
from pathlib import Path
import shutil
import subprocess
import sys

root, stage = map(Path, sys.argv[1:])
platform = Path('packaging/aivuda')
panel = Path('extras/web_panel')
files = subprocess.check_output(['git', '-C', root, 'ls-files', '-z']).decode().split('\0')
for entry in filter(None, files):
    src = Path(entry)
    if src.is_relative_to(platform):
        dest = src.relative_to(platform)
        if dest == Path('pack.sh'):
            continue
        if dest == Path('repack.sh'):
            dest = Path('pack.sh')
    elif src.is_relative_to(panel):
        dest = src.relative_to(panel)
    elif src.parts[0] == 'c20d_driver':
        dest = Path('ros_ws/src') / src
    elif src.parts[0] == 'docs':
        dest = src
    elif entry in ('LICENSE', 'README.zh-CN.md'):
        dest = Path('DRIVER_LICENSE' if entry == 'LICENSE' else 'DRIVER_README.md')
    else:
        continue
    target = stage / dest
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(root / src, target)

manual = stage / 'DRIVER_README.md'
manual.write_text(manual.read_text().replace('--from-paths c20d_driver', '--from-paths ros_ws/src')
                  .replace('](c20d_driver/', '](ros_ws/src/c20d_driver/')
                  .replace('](LICENSE)', '](DRIVER_LICENSE)'))

# The embedded page receives its gateway contract at assembly time.
page = stage / 'ui/index.html'
markup = page.read_text()
marker = 'data-api=""'
assert markup.count(marker) == 1, 'Cannot configure the embedded UI'
page.write_text(markup.replace(marker, 'data-api="/c20d-control/api" '
    'data-token-key="aivuda_ui_token" data-locale-key="aivuda_ui_locale" '
    'data-logs="/aivuda_os/api/apps/app_gimbal_control_c20d_20260526_512d09/logs"'))
PY
name=$(python3 - "$stage/manifest.yaml" <<'PY'
from pathlib import Path
import re
import sys
import yaml

manifest = yaml.safe_load(Path(sys.argv[1]).read_text())
parts = [manifest[key] for key in ('app_id', 'version')]
if not all(re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._+-]*', value) for value in parts):
    raise SystemExit('Invalid manifest app ID or version')
print('-'.join(parts) + '.tar.gz')
PY
)
(cd "$stage" && find . -type f -printf '%P\0' | LC_ALL=C sort -z |
    tar --null -T - --mtime=@0 --owner=0 --group=0 --numeric-owner \
        --mode='u+rwX,go+rX,go-w' -cf -) | gzip -n > "$archive"
chmod 644 "$archive"
mv -- "$archive" "$out/$name"
printf '%s\n' "$out/$name"
