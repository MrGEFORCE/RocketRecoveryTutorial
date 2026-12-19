import unittest
from unittest.mock import MagicMock, patch


@patch("time.sleep")
@patch("krpc.connect")
class MultiRocket(unittest.TestCase):
    def test_multi(self, connect, sleep):
        from multi_rocket import launch
        conn = connect.return_value
        conn.space_center.vessels = [MagicMock() for _ in range(4)]
        conn.add_stream.return_value.return_value = 501
        launch.main()
        for vessel in conn.space_center.vessels:
            vessel.auto_pilot.disengage.assert_called_once()
