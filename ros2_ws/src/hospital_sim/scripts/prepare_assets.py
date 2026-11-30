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


# Solid clothing per patient (top and bottom the same colour, red/yellow/green).
# Keep in sync with config/hospital_layout.yaml people.*.asset/upper/lower.
PATIENT_VARIANTS = [
    ('patient_green', (0.10, 0.65, 0.15)),
    ('patient_red', (0.85, 0.10, 0.10)),
    ('patient_yellow', (0.90, 0.80, 0.10)),
]

# Corridor passers-by (config/hospital_lobby_layout.yaml passersby.*.asset). Neutral colours
# that no patient wears, so a passer-by is never an appearance match for the delivery target.
PASSERBY_VARIANTS = [
    ('passerby_gray', (0.50, 0.50, 0.50)),
    ('passerby_navy', (0.10, 0.15, 0.45)),
]

# Re-identification distractors (only used by scripts/sim/capture_reid_frames.py, not by any world).
# Deliberately close to patient_green (0.10, 0.65, 0.15) so that colour alone struggles:
# same top with a different bottom, the reverse, and nearby greens. (name, upper RGB, lower RGB).
REID_DISTRACTOR_VARIANTS = [
    ('reid_green_black', (0.10, 0.65, 0.15), (0.08, 0.08, 0.08)),
    ('reid_green_white', (0.10, 0.65, 0.15), (0.90, 0.90, 0.90)),
    ('reid_black_green', (0.08, 0.08, 0.08), (0.10, 0.65, 0.15)),
    ('reid_darkgreen', (0.05, 0.40, 0.10), (0.05, 0.40, 0.10)),
    ('reid_teal', (0.10, 0.55, 0.45), (0.10, 0.55, 0.45)),
    # Held-out set (added 2026-12-01, after the first comparison): other near-greens and combinations,
    # for checking settings chosen on the first set.
    ('reid_lightgreen', (0.35, 0.80, 0.40), (0.35, 0.80, 0.40)),
    ('reid_olive', (0.35, 0.45, 0.08), (0.35, 0.45, 0.08)),
    ('reid_green_navy', (0.10, 0.65, 0.15), (0.10, 0.15, 0.45)),
    ('reid_darkgreen_green', (0.05, 0.40, 0.10), (0.10, 0.65, 0.15)),
]


def garment_part(hsv):
    """Classify one texel of the MaleVisitor texture (OpenCV HSV, H 0-179).

    The original texture has a purple T-shirt (H ~130) and khaki trousers (H ~15, S ~80,
    V ~115); skin is H 7-10 with S ~110 and V 120-220, hair/shoes are unsaturated.
    """
    h, s, v = (int(x) for x in hsv)
    if 115 <= h <= 145 and s >= 50:
        return 'upper'
    if 11 <= h <= 22 and 50 <= s <= 100 and v <= 150:
        return 'lower'
    return None


def garments(text, texture_hsv):
    """Recolour T-shirt and trouser faces as solid clothing; keep skin, hair, shoes and phone.

    Each MaleVisitor face is classified by the texture colour at its UV centroid, so the
    whole garment (including its purple bands and the khaki waistband) becomes one material.
    ``texture_hsv`` is the MaleVisitor.png texture converted to OpenCV HSV.
    """
    height, width = texture_hsv.shape[:2]
    uvs = []
    original = current = None
    out = []
    for line in text.splitlines():
        if line.startswith('vt '):
            uvs.append(tuple(float(v) for v in line.split()[1:3]))
        if line.startswith('usemtl '):
            original = line.split()[1]
            continue
        if line.startswith('f '):
            material = original
            if original == 'MaleVisitor':
                refs = [t.split('/') for t in line.split()[1:]]
                if all(len(r) > 1 and r[1] for r in refs):
                    u = sum(uvs[int(r[1]) - 1][0] for r in refs) / len(refs)
                    v = sum(uvs[int(r[1]) - 1][1] for r in refs) / len(refs)
                    px = min(width - 1, max(0, round((u % 1.0) * (width - 1))))
                    py = min(height - 1, max(0, round((1.0 - v % 1.0) * (height - 1))))
                    part = garment_part(texture_hsv[py, px])
                    if part:
                        material = f'clothing_{part}'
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
        import cv2  # only needed for the texture-based garment recolouring
        texture = cv2.imread(str(male / 'meshes/MaleVisitor.png'))
        if texture is None:
            raise FileNotFoundError('MaleVisitor.png texture missing from the Fuel archive')
        texture_hsv = cv2.cvtColor(texture, cv2.COLOR_BGR2HSV)
        variants = [(n, rgb, rgb) for n, rgb in PATIENT_VARIANTS + PASSERBY_VARIANTS] + REID_DISTRACTOR_VARIANTS
        for name, upper_rgb, lower_rgb in variants:
            target = stage / name
            shutil.copytree(male, target)
            obj = target / 'meshes/MaleVisitorStatic.obj'
            obj.write_text(garments(obj.read_text(), texture_hsv))
            mtl = target / 'meshes/MaleVisitorStatic.mtl'
            with mtl.open('a') as f:
                for part, rgb in (('upper', upper_rgb), ('lower', lower_rgb)):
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
    print(f'Prepared {len(manifest["assets"])} source models and {len(PATIENT_VARIANTS)} patient and {len(PASSERBY_VARIANTS)} passer-by and {len(REID_DISTRACTOR_VARIANTS)} re-id distractor variants: {args.output}')


if __name__ == '__main__':
    main()
