from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from robot_description.runtime import command_for, inspect_urdf, write_params


URDF = """<robot name="test">
  <link name="base_link"/>
  <link name="sensor"/>
  <joint name="sensor_joint" type="fixed">
    <parent link="base_link"/>
    <child link="sensor"/>
  </joint>
</robot>"""


class RuntimeTest(unittest.TestCase):
    def test_inspect_urdf(self):
        self.assertEqual(inspect_urdf(URDF), ("base_link", 2, 1))

    def test_params_preserve_urdf(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "robot.yaml"
            write_params(path, URDF)
            text = path.read_text(encoding="utf-8")
        self.assertIn("robot_description: |", text)
        self.assertIn('<robot name="test">', text)

    def test_native_command(self):
        command = command_for("native", Path("/tmp/robot.yaml"), "robot_description")
        self.assertEqual(command[-2:], ["--params-file", "/tmp/robot.yaml"])

    def test_docker_command_shares_ipc_and_host_identity(self):
        with patch("robot_description.runtime.os.getuid", return_value=1001, create=True), \
                patch("robot_description.runtime.os.getgid", return_value=1002, create=True):
            command = command_for("docker", Path("/tmp/robot.yaml"), "robot_description")
        user_index = command.index("--user")
        self.assertEqual(command[user_index + 1], "1001:1002")
        self.assertEqual(command[command.index("--ipc") + 1], "host")
        self.assertEqual(command[command.index("-e") + 1], "HOME=/tmp")
        self.assertEqual(command[command.index("--network") + 1], "host")
        self.assertIn("/tmp/robot.yaml:/run/robonix/robot_description.yaml:ro", command)


if __name__ == "__main__":
    unittest.main()
