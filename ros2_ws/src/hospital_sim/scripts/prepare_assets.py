#!/usr/bin/env python3
"""Prepare pinned public models before colcon build; never download during launch."""
import argparse
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import stat
import subprocess
import tempfile
import zipfile

PKG = Path(__file__).resolve().parents[1]


def safe_path(name):
    p = PurePosixPath(name)
    if not name or p.is_absolute() or '..' in p.parts or '\\' in name or ':' in name:
        raise ValueError(f'unsafe asset path: {name}')
    return p


def fetch(source, cache, offline):
    digest = source['sha256']
    if not re.fullmatch('[0-9a-f]{64}', digest):
        raise ValueError('invalid SHA-256')
    cache.mkdir(parents=True, exist_ok=True)
    p = cache / digest
    if p.exists():
        data = p.read_bytes()
    else:
        if offline:
            raise FileNotFoundError(f'offline cache missing: {digest}; run prepare_assets.py online first')
        if not source['url'].startswith('https://'):
            raise ValueError('asset URL must use HTTPS')
        # curl uses the OS trust store on Mac and Linux; certificate checks stay enabled.
        data = subprocess.run(['curl', '--fail', '--silent', '--show-error', '--location',
                               '--proto', '=https', '--proto-redir', '=https', '--max-time', '120',
                               source['url']], check=True, stdout=subprocess.PIPE).stdout
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f'SHA-256 mismatch: {source["url"]}')
    if not p.exists():
        with tempfile.NamedTemporaryFile(dir=cache, delete=False) as f:
            f.write(data)
            tmp = Path(f.name)
        os.replace(tmp, p)
    return data


def unpack(data, output):
    with zipfile.ZipFile(io.BytesIO(data)) as z:
        for info in z.infolist():
            safe_path(info.filename)
            if stat.S_ISLNK(info.external_attr >> 16):
                raise ValueError('archive symlink not allowed')
        for info in z.infolist():
            dest = output / info.filename
            if info.is_dir():
                dest.mkdir(parents=True, exist_ok=True)
            else:
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_bytes(z.read(info))


def garments(text):
    """Assign conservative horizontal clothing bands; retain head/hands/phone material.

    This is geometric recolouring of the fixed version-2 mesh, not semantic segmentation.
    Faces crossing a band boundary retain their original material.
    """
    vertices = []
    original = current = None
    out = []
    for line in text.splitlines():
        if line.startswith('v '):
            vertices.append(tuple(float(v) for v in line.split()[1:4]))
        if line.startswith('usemtl '):
            original = line.split()[1]
            continue
        if line.startswith('f '):
            material = original
            points = [vertices[int(t.split('/')[0]) - 1] for t in line.split()[1:]]
            if original == 'MaleVisitor':
                if all(0.14 <= v[2] <= 0.90 for v in points):
                    material = 'clothing_lower'
                elif all(0.98 <= v[2] <= 1.43 and -0.14 <= v[0] <= 0.17 for v in points):
                    material = 'clothing_upper'
            if material != current:
                out.append('usemtl ' + material)
                current = material
        out.append(line)
    return '\n'.join(out) + '\n'


def model_config(name):
    return f'<model><name>{name}</name><version>1</version><sdf version="1.9">model.sdf</sdf></model>\n'


def prepare(manifest, cache, output, offline):
    if manifest['schema_version'] != 1:
        raise ValueError('unsupported asset manifest version')
    output.parent.mkdir(parents=True, exist_ok=True)
    # Build all assets before replacing the previous set; failures preserve the old output.
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        stage = Path(tmp) / 'models'
        stage.mkdir()
        for asset in manifest['assets']:
            name = str(safe_path(asset['id']))
            target = stage / name
            target.mkdir()
            if 'archive' in asset:
                unpack(fetch(asset['archive'], cache, offline), target)
            else:
                for source in asset['files']:
                    p = target / safe_path(source['path'])
                    p.parent.mkdir(parents=True, exist_ok=True)
                    p.write_bytes(fetch(source, cache, offline))
            (target / 'SOURCE.json').write_text(json.dumps(asset, indent=2) + '\n')
            (target / 'ATTRIBUTION.txt').write_text(
                f'{name} — {asset["author"]}\n{asset["source_url"]}\n'
                f'Version: {asset["revision"]}\nLicense: {asset["license"]}\n'
                f'{asset.get("license_url", "See LICENSE and NOTICE")}\nChanges: {asset["modifications"]}\n')
        male = stage / 'MaleVisitorOnPhone'
        for name, upper, lower in [('patient_blue_black', (.10, .25, .85), (.05, .05, .05)),
                                  ('patient_red_black', (.85, .10, .10), (.05, .05, .05)),
                                  ('patient_blue_light', (.10, .25, .85), (.85, .85, .80))]:
            target = stage / name
            shutil.copytree(male, target)
            obj = target / 'meshes/MaleVisitorStatic.obj'
            obj.write_text(garments(obj.read_text()))
            mtl = target / 'meshes/MaleVisitorStatic.mtl'
            with mtl.open('a') as f:
                for part, rgb in [('upper', upper), ('lower', lower)]:
                    color = ' '.join(str(c) for c in rgb)
                    f.write(f'\nnewmtl clothing_{part}\nKa {color}\nKd {color}\nKs 0 0 0\nd 1\nillum 1\n')
            sdf = (target / 'model.sdf').read_text().replace('model://MaleVisitorOnPhone/', f'model://{name}/').replace('name="MaleVisitorOnPhone"', f'name="{name}"')
            (target / 'model.sdf').write_text(sdf)
            (target / 'model.config').write_text(model_config(name))
        # Fuel Chair has no static flag. These are furniture, not freely moving objects.
        chair = stage / 'Chair/model.sdf'
        chair.write_text(chair.read_text().replace('<link name="body">', '<static>true</static><link name="body">'))
        (stage / 'READY.json').write_text(json.dumps({'manifest_sha256': hashlib.sha256(
            json.dumps(manifest, sort_keys=True).encode()).hexdigest()}, indent=2) + '\n')
        backup = output.with_name(output.name + '.previous')
        if backup.exists():
            raise FileExistsError(f'resolve previous interrupted installation first: {backup}')
        if output.exists():
            output.rename(backup)
        try:
            stage.rename(output)
        except OSError:
            if backup.exists():
                backup.rename(output)
            raise
        if backup.exists():
            shutil.rmtree(backup)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, default=PKG.parents[2] / 'assets/cache')
    parser.add_argument('--output', type=Path, default=PKG / 'models/public_assets')
    parser.add_argument('--offline', action='store_true')
    args = parser.parse_args()
    manifest = json.loads((PKG / 'config/public_assets.json').read_text())
    prepare(manifest, args.cache, args.output, args.offline)
    print(f'Prepared {len(manifest["assets"])} source models and 3 patient variants: {args.output}')


if __name__ == '__main__':
    main()
