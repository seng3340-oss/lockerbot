"""Download exact existing artifacts via HTTPS; never runs a Git command."""
import hashlib
import json
from pathlib import Path
import urllib.request

ROOT = Path(__file__).resolve().parent


def main():
    manifest = json.loads((ROOT / 'assets_manifest.json').read_text())
    records = []
    for entry in manifest['files']:
        target = ROOT / 'assets' / entry['target']
        url = ('https://raw.githubusercontent.com/' + manifest['repository'] + '/' +
               manifest['commit'] + '/' + entry['repository_path'])
        if target.exists():
            data = target.read_bytes()
        else:
            with urllib.request.urlopen(url, timeout=60) as response:
                data = response.read()
        blob_hash = hashlib.sha1(b'blob ' + str(len(data)).encode() + b'\0' + data).hexdigest()
        if len(data) != entry['size'] or blob_hash != entry['git_blob_sha1']:
            raise ValueError('원본과 다른 파일입니다: ' + entry['repository_path'])
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            target.write_bytes(data)
        records.append(dict(target=entry['target'], size=len(data), sha256=hashlib.sha256(data).hexdigest()))
    (ROOT / 'assets' / 'verified.json').write_text(json.dumps(records, indent=2) + '\n')
    print(json.dumps(records, indent=2))


if __name__ == '__main__':
    main()
