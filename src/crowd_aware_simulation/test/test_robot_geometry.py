"""Offline description-to-SDF regression checks; no Gazebo is started."""
import importlib.util
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import xacro

script = Path(__file__).resolve().parents[1] / 'scripts/prepare_scene.py'
spec = importlib.util.spec_from_file_location('scene', script)
scene = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scene)
if len(sys.argv) > 1:
    description = Path(sys.argv.pop(1)).resolve()
else:
    from ament_index_python.packages import get_package_share_directory
    description = Path(get_package_share_directory('iwalk_description'))


class RobotGeometry(unittest.TestCase):
    def setUp(self):
        self.robot = ET.fromstring(xacro.process_file(str(description/'urdf/iwalk.urdf.xacro')).toxml())
        self.frames = scene.robot_frames(self.robot, 'sim_base')

    def test_mount_and_existing_physical_frames(self):
        np.testing.assert_allclose(self.frames['laser_frame'][:3, 3], [0.642, 0, 0.35])
        np.testing.assert_allclose(self.frames['laser_frame'][:3, :3], np.eye(3))
        np.testing.assert_allclose(self.frames['base_link'][:3, 3], [0, 0, 0.095])
        np.testing.assert_allclose(self.frames['base_footprint'][:3, 3], [0.2619, 0, 0], atol=1e-12)
        for side, y in [('left', 0.27), ('right', -0.27)]:
            np.testing.assert_allclose(self.frames[f'{side}_rear_wheel_link'][:3, 3], [0, y, 0.095])
        for side, y in [('left', 0.225), ('right', -0.225)]:
            np.testing.assert_allclose(self.frames[f'{side}_front_wheel_link'][:3, 3], [0.4383, y, 0.095], atol=1e-12)

    def test_sdf_preserves_each_collision_geometry_and_pose(self):
        chassis = ET.Element('link', name='chassis')
        scene.append_description_geometry(chassis, self.robot, self.frames, description, 'laser_frame')
        originals = [(link, element) for link in self.robot.findall('link') for element in link.findall('collision')]
        copied = chassis.findall('collision')
        self.assertEqual(len(originals), len(copied))
        self.assertFalse(any(e.get('name') == 'navigation_envelope' for e in copied))
        for (link, source), target in zip(originals, copied):
            expected = ET.Element('collision')
            scene.sdf_geometry(expected, list(source.find('geometry'))[0], description)
            self.assertEqual(ET.tostring(expected.find('geometry')), ET.tostring(target.find('geometry')))
            tf = self.frames[link.get('name')] @ scene.transform(source.find('origin'))
            np.testing.assert_allclose(list(map(float, target.findtext('pose').split())), list(map(float, scene.pose(tf).split())))

    def test_body_uses_physical_mesh_instead_of_filled_box(self):
        collision = self.robot.find("link[@name='base_link']/collision[@name='iwalk_body_collision']")
        self.assertIsNotNone(collision.find('geometry/mesh'))
        self.assertIsNone(collision.find('geometry/box'))
        points = scene.geometry_points(collision.find('geometry/mesh'), description)
        self.assertTrue(np.isfinite(points).all())
        self.assertGreater(len(points), 0)


    def test_planar_extents_match_experiment_config(self):
        """front/rear_extent in experiment.yaml must be the URDF-derived ones (CAD model), not
        a larger hand-set envelope; the floor is touched but never penetrated."""
        import yaml
        chassis = ET.Element('link', name='chassis')
        pts = scene.append_description_geometry(chassis, self.robot, self.frames, description, 'laser_frame')
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/experiment.yaml').read_text())
        dwal = cfg['experiment']['dwal']
        self.assertAlmostEqual(pts[:, 0].max(), dwal['front_extent'], delta=0.003)
        self.assertAlmostEqual(-pts[:, 0].min(), dwal['rear_extent'], delta=0.003)
        np.testing.assert_allclose([pts[:, 1].min(), pts[:, 1].max()], [-0.29, 0.29], atol=0.003)
        self.assertGreater(pts[:, 2].min(), -1e-3)   # sim_base frame: z = 0 is the floor
        self.assertLess(pts[:, 2].min(), 1e-3)
        laser = self.frames['laser_frame'][:3, 3]
        self.assertGreater(laser[0], pts[:, 0].max())  # outside the self-filter box

    def test_meshes_are_the_cad_model(self):
        meshes = {m.get('filename') for m in self.robot.iter('mesh')}
        self.assertEqual(meshes, {'package://iwalk_description/meshes/iwalk_body_visual.stl',
                                  'package://iwalk_description/meshes/iwalk_body_collision.stl'})
        for m in self.robot.iter('mesh'):
            self.assertEqual(m.get('scale'), '1.0 1.0 1.0')


if __name__ == '__main__':
    unittest.main()
