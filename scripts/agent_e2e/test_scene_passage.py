"""A valid corridor must pass a whole-body sweep; blocked mutations must fail."""
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from validate_scene_passage import validate

REPO = Path(__file__).resolve().parents[2]
SCENE = REPO/'workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_clear_gate_3615778749.scn'
ROUTE = json.loads((REPO/'youlong/tmp/clear_gate_3615778749/route_for_offline_validation_only.json').read_text())


class SceneTests(unittest.TestCase):
    def test_whole_route_clears_every_prop_with_attitude_error(self):
        report = validate(SCENE, ROUTE)
        self.assertTrue(report['theoretical_passage_verified'])
        self.assertGreater(report['legs'][-1]['minimum_clearance_m'], .10)
        root = ET.parse(SCENE).getroot()
        for node in root.findall('static'):
            if node.get('name') in ('CommFlareRed', 'CommFlareBlue', 'CommFlareYellow'):
                self.assertEqual(float(node.find('dimensions').get('height')), .8)
                self.assertEqual(float(node.find('dimensions').get('radius')), .008)
                self.assertEqual(node.find('world_transform').get('rpy'), '0 0 0')
            self.assertNotIn('MidWeight', node.get('name'))

    def test_pole_in_opening_is_rejected_even_when_centreline_misses_it(self):
        # Shift one pole to 20cm beside the path: the centreline stays clear,
        # but the vehicle's side intersects it. A point-only check would miss it.
        root = ET.parse(SCENE).getroot()
        pole = next(n for n in root.findall('static') if n.get('name') == 'CommFlareBlue')
        pole.find('world_transform').set('xyz', '16 2.2 1.2')
        # Mesh lookup remains relative to the original Data directory.
        import validate_scene_passage as checker
        original = checker.body_mesh_bounds
        with tempfile.TemporaryDirectory() as directory:
            modified = Path(directory)/'blocked.scn'
            ET.ElementTree(root).write(modified)
            checker.body_mesh_bounds = lambda _: original(SCENE.parent)
            try:
                with self.assertRaisesRegex(AssertionError, 'overlaps CommFlareBlue'):
                    validate(modified, ROUTE)
            finally:
                checker.body_mesh_bounds = original


if __name__ == '__main__':
    unittest.main()
