"""Exercise the driver loop with a simulated serial port and ROS executor."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock


class DriverTests(unittest.TestCase):
    def test_forward_fragments_even_without_valid_nmea(self):
        path = Path(__file__).resolve().parents[1] / 'scripts' / 'f9p_driver.py'
        tree = ast.parse(path.read_text(encoding='utf-8'))
        driver = next(n for n in tree.body if isinstance(n, ast.ClassDef))
        port = Mock()
        port.in_waiting = 1
        port.readline.side_effect = [b'\xff\n', b'', b'\n']
        chunks = [b'\xd3\x00', b'\x01', b'\xaa\xbb\xcc\xdd']
        pending = list(chunks)
        executor = Mock()
        scope = dict(Node=object, UInt8MultiArray=object,
                     serial=SimpleNamespace(Serial=lambda **kw: port, SerialException=OSError),
                     SingleThreadedExecutor=lambda: executor,
                     rclpy=SimpleNamespace(ok=lambda: bool(pending)))
        exec(compile(ast.Module(body=[driver], type_ignores=[]), str(path), 'exec'), scope)
        node = object.__new__(scope['F9PDriverNode'])
        node.serial_port, node.serial_baud = 'fake', 230400
        node.debug = False
        node.get_logger = Mock()
        executor.spin_once.side_effect = lambda **kw: node.cb_rtcm_data(
            SimpleNamespace(data=pending.pop(0)))
        node.run()
        self.assertEqual([c.args[0] for c in port.write.call_args_list], chunks)
        port.close.assert_called_once()
