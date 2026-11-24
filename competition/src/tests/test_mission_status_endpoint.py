"""Check that the field supervisor can read progress without a full dashboard."""
from http.server import ThreadingHTTPServer
import json
import threading
from types import SimpleNamespace
import unittest
from urllib.request import urlopen

from perception_web_test import make_handler


class MissionStatusTest(unittest.TestCase):
    def test_departure_and_parked_are_current(self):
        parking = {'state': 'parking_final'}
        departure = {'state': 'rolling_bay_exit', 'reason': 'ok', 'exit_lane_m': .8}
        shared = SimpleNamespace(unpark_snapshot=departure.copy, smart_parking_snapshot=parking.copy)
        perception = SimpleNamespace(shared=shared)
        with ThreadingHTTPServer(('127.0.0.1', 0), make_handler(perception, SimpleNamespace(http_log=False))) as server:
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                url = f'http://127.0.0.1:{server.server_port}/mission-status'
                with urlopen(url, timeout=2) as response:
                    self.assertEqual(json.load(response), {'unpark': departure, 'smart_parking': parking})
                parking.update(state='parked', final_attempt=1)
                with urlopen(url, timeout=2) as response:
                    self.assertEqual(json.load(response)['smart_parking'], parking)
            finally:
                server.shutdown()
                thread.join()


if __name__ == '__main__':
    unittest.main()
