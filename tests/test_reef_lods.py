"""Host-only checks for terrain assets and scenario generation."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'data/coral_reef'


def load_tool(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


obj = load_tool('make_lods')


def generate(tmp_path, command='standalone', *options):
    output = tmp_path / 'generated.scn'
    subprocess.run([sys.executable, '-s', str(ROOT / 'tools/build_scenario.py'),
                    command, '-o', str(output), *options], check=True, capture_output=True)
    return output


def test_obj_round_trip_independent_indices_and_materials(tmp_path):
    source = tmp_path / 'source.obj'
    source.write_text('mtllib reef.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\n'
                      'vt 0 0\nvt 1 0\nvt 0 1\nvn 0 0 1\nusemtl Sand\n'
                      'f -3/3/1 -2/1/1 -1/2/1\nusemtl Rock\nf 3/2/1 2/1/1 1/3/1\n')
    original = obj.read_obj(source)
    output = tmp_path / 'output.obj'
    obj.write_obj(output, original)
    result = obj.read_obj(output)
    for name in ('vertices', 'uv', 'normals', 'faces'):
        np.testing.assert_allclose(getattr(result, name), getattr(original, name))
    assert result.materials == original.materials
    assert result.libraries == original.libraries


def test_simplify_transfers_planar_uv_and_recomputes_normals(monkeypatch, tmp_path):
    source = tmp_path / 'source.obj'
    source.write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\n'
                      'vt 0 0\nvt 2 0\nvt 0 2\nvn 0 0 1\nf 1/1/1 2/2/1 3/3/1\n')
    # Exercise attribute transfer without requiring the optional decimator on the host.
    monkeypatch.setattr(obj, 'decimate', lambda v, f, target: (v, f))
    result = obj.simplify(obj.read_obj(source), 1)
    np.testing.assert_allclose(result.uv, result.vertices[:, :2] * 2, atol=1e-12)
    np.testing.assert_allclose(result.normals, [[0, 0, 1]] * len(result.normals))


@pytest.mark.parametrize('row', json.loads((DATA / 'lod_report.json').read_text()),
                         ids=lambda row: row['source'])
def test_lod_assets_match_report_and_preserve_attributes(row):
    source, output = DATA / row['source'], DATA / row['output']
    assert hashlib.sha256(source.read_bytes()).hexdigest() == row['source_sha256']
    assert hashlib.sha256(output.read_bytes()).hexdigest() == row['output_sha256']
    original, lod = obj.read_obj(source), obj.read_obj(output)
    assert len(original.faces) == row['original_faces']
    assert len(lod.faces) == row['faces']
    assert abs(len(lod.faces) - row['target_faces']) <= 4
    assert output.stat().st_size == row['bytes']
    assert len(lod.uv) == row['uv_count']
    assert len(lod.normals) == row['normal_count']
    assert bool(len(original.uv)) == bool(len(lod.uv))
    assert bool(len(original.normals)) == bool(len(lod.normals))
    assert lod.libraries == original.libraries
    assert set(lod.materials) == set(original.materials)
    for column, pool in enumerate((lod.vertices, lod.uv, lod.normals)):
        assert np.isfinite(pool).all()
        indices = lod.faces[:, :, column]
        assert np.all((indices >= 0) & (indices < len(pool))) if len(pool) else np.all(indices == -1)
    np.testing.assert_allclose(np.linalg.norm(lod.normals, axis=1), 1, atol=1e-7)
    tri = lod.vertices[lod.faces[:, :, 0]]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    valid = np.linalg.norm(normals, axis=1) > 1e-12
    dots = np.einsum('ij,ikj->ik', normals[valid], lod.normals[lod.faces[valid, :, 2]])
    assert np.mean(dots <= 0) < 1e-3
    if len(lod.uv):
        chart = obj.planar_uv(original)
        assert chart is not None
        corners = lod.faces.reshape(-1, 3)
        expected = np.column_stack((lod.vertices[corners[:, 0], :2], np.ones(len(corners)))) @ chart
        np.testing.assert_allclose(lod.uv[corners[:, 1]], expected, atol=2e-4)


@pytest.mark.parametrize('command,options,filename', [
    ('standalone', [], 'coral_reef_world.scn'),
    ('standalone', ['--lowpoly'], 'coral_reef_world_lowpoly.scn'),
    ('fragment', [], 'coral_reef_fragment.scn'),
])
def test_shipped_scenarios_are_reproducible(tmp_path, command, options, filename):
    output = generate(tmp_path, command, *options)
    assert output.read_bytes() == (ROOT / 'scenarios' / filename).read_bytes()
    root = ET.parse(output).getroot()
    for element in root.iter('mesh'):
        assert (ROOT / 'data' / element.get('filename')).is_file()


@pytest.mark.parametrize('command', ['standalone', 'fragment', 'merge'])
def test_lod_changes_only_terrain_visuals_and_particle_setting(tmp_path, command):
    options = ['--prefix', '/custom/reef/', '--offset', '1', '2', '3', '--scale', '0.5',
               '--name-prefix', 'Test_', '--lowpoly', '--num-corals', '2']
    if command == 'merge':
        source = tmp_path / 'input.scn'
        source.write_text('<scenario><environment><ocean><water density="1025"/>'
                          '<particles enabled="true"/></ocean></environment>'
                          '<sensor type="camera"><resolution x="1280" y="720"/></sensor></scenario>')
        options += ['--into', str(source)]
    original = ET.parse(generate(tmp_path, command, *options, '--lod', 'original', '--particles')).getroot()
    lod = ET.parse(generate(tmp_path, command, *options)).getroot()
    for mesh in original.findall('.//static/visual/mesh'):
        filename = mesh.get('filename')
        if filename.endswith(('/seabed.obj', '/rocks.obj')):
            mesh.set('filename', filename[:-4] + '_lod1.obj')
        else:
            assert filename.endswith('_phy.obj')
    for particles in original.findall('environment/ocean/particles'):
        particles.set('enabled', 'false')
    assert ET.tostring(original) == ET.tostring(lod)
    explicit_off = ET.parse(generate(tmp_path, command, *options, '--no-particles')).getroot()
    assert ET.tostring(explicit_off) == ET.tostring(lod)


@pytest.mark.parametrize('ocean', ['<ocean><water density="1025"/></ocean>', ''])
def test_merge_particle_setting_with_missing_elements(tmp_path, ocean):
    source = tmp_path / 'input.scn'
    source.write_text('<scenario><environment>' + ocean + '</environment></scenario>')
    root = ET.parse(generate(tmp_path, 'merge', '--into', str(source), '--no-corals')).getroot()
    particles = root.findall('environment/ocean/particles')
    assert [p.get('enabled') for p in particles] == (['false'] if ocean else [])
