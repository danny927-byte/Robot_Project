"""Asset integrity, safe extraction and garment material regression tests (no ROS)."""
import hashlib
import io
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile
import shutil
import xml.etree.ElementTree as ET
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import prepare_assets as pa


class PublicAssetTests(unittest.TestCase):
    def test_corrupt_cache_rejected_offline(self):
        with tempfile.TemporaryDirectory() as d:
            cache = Path(d)
            expected = hashlib.sha256(b'expected').hexdigest()
            (cache / expected).write_bytes(b'corrupt')
            with self.assertRaisesRegex(ValueError, 'SHA-256'):
                pa.fetch({'url': 'https://example.invalid/model', 'sha256': expected}, cache, True)

    def test_offline_valid_cache_needs_no_network(self):
        with tempfile.TemporaryDirectory() as d:
            cache = Path(d)
            digest = hashlib.sha256(b'valid').hexdigest()
            (cache / digest).write_bytes(b'valid')
            self.assertEqual(pa.fetch({'url': 'https://example.invalid/model', 'sha256': digest}, cache, True), b'valid')

    def test_archive_traversal_and_symlinks_rejected(self):
        for name, mode in [('../escape', 0), ('/absolute', 0), ('link', 0o120777 << 16)]:
            with self.subTest(name=name), tempfile.TemporaryDirectory() as d:
                buf = io.BytesIO()
                with zipfile.ZipFile(buf, 'w') as z:
                    info = zipfile.ZipInfo(name)
                    info.external_attr = mode
                    z.writestr(info, 'data')
                with self.assertRaises(ValueError):
                    pa.unpack(buf.getvalue(), Path(d))
                self.assertFalse((Path(d) / 'escape').exists())

    def test_garments_follow_texture_colour_and_keep_skin_and_phone(self):
        import numpy as np
        # 2x2 HSV texture: purple shirt, khaki trousers, skin, dark shoe.
        hsv = np.array([[[130, 97, 140], [15, 80, 118]],
                        [[8, 112, 193], [0, 0, 45]]], np.uint8)
        # UV centroids: (0.25, 0.75) -> row 0 col 0, (0.75, 0.75) -> row 0 col 1,
        #               (0.25, 0.25) -> row 1 col 0, (0.75, 0.25) -> row 1 col 1.
        obj = ('v 0 0 0\nv 1 0 0\nv 0 1 0\n'
               'vt 0.25 0.75\nvt 0.75 0.75\nvt 0.25 0.25\nvt 0.75 0.25\n'
               'usemtl MaleVisitor\n'
               'f 1/1 2/1 3/1\nf 1/2 2/2 3/2\nf 1/3 2/3 3/3\nf 1/4 2/4 3/4\n'
               'usemtl Phone\nf 1/1 2/1 3/1\n')
        changed = pa.garments(obj, hsv)
        self.assertIn('usemtl clothing_upper\nf 1/1 2/1 3/1', changed)
        self.assertIn('usemtl clothing_lower\nf 1/2 2/2 3/2', changed)
        self.assertIn('usemtl MaleVisitor\nf 1/3 2/3 3/3\nf 1/4 2/4 3/4', changed)
        self.assertTrue(changed.endswith('usemtl Phone\nf 1/1 2/1 3/1\n'))

    def test_person_variants_match_layouts(self):
        import yaml
        config = Path(__file__).resolve().parents[1] / 'config'
        patients = {n: (u, l) for n, u, l in pa.PATIENT_VARIANTS}
        passersby = {n: (u, l) for n, u, l in pa.PASSERBY_VARIANTS}
        for layout_file in ('hospital_layout.yaml', 'hospital_lobby_layout.yaml',
                            'hospital_reobserve_layout.yaml'):
            layout = yaml.safe_load((config / layout_file).read_text())
            for name, spec in layout['people'].items():
                with self.subTest(layout=layout_file, person=name):
                    self.assertIn(spec['asset'], patients)
                    self.assertEqual(tuple(spec['upper']), patients[spec['asset']][0])
                    self.assertEqual(tuple(spec['lower']), patients[spec['asset']][1])
            for name, spec in layout.get('passersby', {}).items():
                with self.subTest(layout=layout_file, passerby=name):
                    self.assertIn(spec['asset'], passersby)

    def test_clothing_mtl_colours_upper_and_lower_separately(self):
        mtl = pa.clothing_mtl((0.1, 0.3, 0.8), (0.05, 0.05, 0.05))
        self.assertIn('newmtl clothing_upper\nKa 0.1 0.3 0.8\nKd 0.1 0.3 0.8\n', mtl)
        self.assertIn('newmtl clothing_lower\nKa 0.05 0.05 0.05\nKd 0.05 0.05 0.05\n', mtl)

    def test_original_variants_keep_one_colour_and_appended_material_text(self):
        # Byte-for-byte the text the single-colour version appended (hospital_small regression).
        variants = {n: (u, l) for n, u, l in pa.PATIENT_VARIANTS + pa.PASSERBY_VARIANTS}
        for name in ('patient_green', 'patient_red', 'patient_yellow', 'passerby_gray', 'passerby_navy'):
            upper, lower = variants[name]
            self.assertEqual(upper, lower, name)
            color = ' '.join(str(c) for c in upper)
            old = ''.join(f'\nnewmtl clothing_{p}\nKa {color}\nKd {color}\nKs 0 0 0\nd 1\nillum 1\n'
                          for p in ('upper', 'lower'))
            self.assertEqual(pa.clothing_mtl(upper, lower), old, name)

    def test_lookalike_patients_share_upper_and_differ_in_lower(self):
        variants = {n: (u, l) for n, u, l in pa.PATIENT_VARIANTS}
        target, lookalike = variants['patient_blue_black'], variants['patient_blue_beige']
        self.assertEqual(target[0], lookalike[0])
        self.assertGreater(max(abs(a - b) for a, b in zip(target[1], lookalike[1])), 0.5)

    def test_passerby_colours_differ_from_patients(self):
        for name, upper, lower in pa.PASSERBY_VARIANTS:
            for patient, pu, pl in pa.PATIENT_VARIANTS:
                for part, rgb, prgb in (('upper', upper, pu), ('lower', lower, pl)):
                    with self.subTest(passerby=name, patient=patient, part=part):
                        self.assertGreater(max(abs(a - b) for a, b in zip(rgb, prgb)), 0.3)

    def test_failed_preparation_preserves_existing_output(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            output = root / 'models'
            output.mkdir()
            (output / 'sentinel').write_text('previous successful preparation')
            manifest = {'schema_version': 1, 'assets': [{'id': 'model', 'archive': {
                'url': 'https://example.invalid/model', 'sha256': '0' * 64}}]}
            with self.assertRaises(FileNotFoundError):
                pa.prepare(manifest, root / 'cache', output, True)
            self.assertEqual((output / 'sentinel').read_text(), 'previous successful preparation')

    def test_prepared_resources_resolve_after_relocation(self):
        pkg = Path(__file__).resolve().parents[1]
        if not (pkg / 'models/public_assets/READY.json').exists():
            self.skipTest('run prepare_assets.py first for real asset relocation verification')
        with tempfile.TemporaryDirectory() as d:
            installed = Path(d) / 'share/hospital_sim'
            shutil.copytree(pkg / 'models', installed / 'models')
            shutil.copytree(pkg / 'worlds', installed / 'worlds')
            paths = [installed / 'models', installed / 'models/public_assets']
            for sdf in installed.rglob('*.sdf'):
                for uri in ET.parse(sdf).iter('uri'):
                    if uri.text.startswith('model://'):
                        rel = uri.text[len('model://'):]
                        self.assertTrue(any((base / rel).exists() for base in paths), f'{sdf}: {uri.text}')
            for obj in installed.rglob('*.obj'):
                for line in obj.read_text().splitlines():
                    if line.startswith('mtllib '):
                        self.assertTrue((obj.parent / line.split(maxsplit=1)[1]).exists(), str(obj))
            for mtl in installed.rglob('*.mtl'):
                for line in mtl.read_text().splitlines():
                    if line.startswith('map_Kd '):
                        self.assertTrue((mtl.parent / line.split(maxsplit=1)[1]).exists(), str(mtl))
            ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
            for dae in installed.rglob('*.dae'):
                for image in ET.parse(dae).findall('.//c:library_images/c:image/c:init_from', ns):
                    self.assertTrue((dae.parent / image.text).exists(), str(dae))

    def test_missing_cache_fails_with_preparation_message(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(FileNotFoundError, 'offline'):
                pa.fetch({'url': 'https://example.invalid/model', 'sha256': '0' * 64}, Path(d), True)

if __name__ == '__main__':
    unittest.main()
