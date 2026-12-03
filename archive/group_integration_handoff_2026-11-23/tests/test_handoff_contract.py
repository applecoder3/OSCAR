from pathlib import Path
import unittest
import yaml

ROOT=Path(__file__).resolve().parents[1]

class HandoffContract(unittest.TestCase):
    def test_ros_ament_resource_present(self):
        self.assertTrue((ROOT/'oscar_preflight/resource/oscar_preflight').is_file())
    def test_nav2_configs_in_sync(self):
        self.assertEqual((ROOT/'config/nav2_rover.yaml').read_bytes(),
                         (ROOT/'oscar_preflight/config/nav2_rover.yaml').read_bytes())
    def test_nav2_guard_envelope(self):
        data=yaml.safe_load((ROOT/'config/nav2_rover.yaml').read_text())
        ctrl=data['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual(ctrl['plugin'],'nav2_mppi_controller::MPPIController')
        self.assertEqual(ctrl['vx_max'],0.15)
        self.assertEqual(ctrl['vy_max'],0.0)
        self.assertEqual(ctrl['wz_max'],0.4)
        self.assertEqual(data['collision_monitor']['ros__parameters']['base_frame_id'],'base_link')
        s=data['velocity_smoother']['ros__parameters']
        self.assertEqual(s['max_velocity'],[0.15,0.0,0.4])
        self.assertEqual(s['min_velocity'],[-0.05,0.0,-0.4])
    def test_nav2_launcher_has_portable_default(self):
        source=(ROOT/'oscar_preflight/launch/rover_nav2.launch.py').read_text()
        self.assertIn("get_package_share_directory('oscar_preflight')",source)
        self.assertNotIn("'/workspace/OSCAR_rover_prototype_v2/config/nav2_rover.yaml'",source)
        self.assertIn("'autostart':'True'",source)

if __name__=='__main__': unittest.main()
