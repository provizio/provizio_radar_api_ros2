#!/usr/bin/python3

# Copyright 2025 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from provizio_radar_api_ros2.srv import SetRadarRange
from provizio_radar_api_ros2.msg import RadarInfo
import test_framework
import threading
import time

# Generous enough for a fast set-range round-trip: the "quick-set" short-circuit relies on the radar's
# range being known from received point clouds, which can lag node startup by a second or two on slower
# runners; until then the request does a full (still quick) request/response round-trip, which must not
# spuriously time out.
TIMEOUT_SEC = 10.0
TIMEOUT_SEC_LONG = 38.0  # As failure to set a range takes 30 seconds
TOTAL_TEST_TIMEOUT = (
    TIMEOUT_SEC_LONG * 5
)  # As the setting is done a few times in this test
WAIT_FOR_SERVICE_TIMEOUT = 5.0
WAIT_FOR_SERVICE_RETRIES = 8
TEST_NAME = "test_set_radar_range"
RADAR_POSITION_ID = 15
RADAR_PC_PORT_NUMBER = 17703
SET_RANGE_PORT_NUMBER = 17704
SET_RADAR_RANGE_START_RANGE = RadarInfo.MEDIUM_RANGE
SET_RANGE_OK_FAST = RadarInfo.SHORT_RANGE
SET_RANGE_OK_SLOW = RadarInfo.LONG_RANGE
SET_RANGE_FAIL = RadarInfo.ULTRA_LONG_RANGE
SET_RANGE_DROP = RadarInfo.HYPER_LONG_RANGE
# Not settable: UNKNOWN_RANGE (what the wrapper reports before it knows the radar's range) and one past
# the last range constant
INVALID_RANGES = [RadarInfo.UNKNOWN_RANGE, RadarInfo.HYPER_LONG_RANGE + 1]
# Comfortably longer than the synthetic radar's SET_RANGE_STALE_REPORT_TIME (0.8 s)
STALE_REPORT_WAIT_SEC = 1.5
# The frame the synthetic radar publishes its radar_info in
RADAR_FRAME_ID = f"provizio_radar_{RADAR_POSITION_ID}"
# A frame no radar publishes, so the wrapper can't know its range: the cache returns UNKNOWN_RANGE for
# it deterministically, not only in the moments before the radar's range is first learned
UNSEEN_FRAME_ID = "provizio_radar_14"
SET_RANGE_IP_ADDRESS = "127.0.0.1"


def report(message):
    print(f"{TEST_NAME}: {message}")


def result_with_timeout(future, timeout=TIMEOUT_SEC):
    time_was = time.time()
    while not future.done():
        if time.time() - time_was >= timeout:
            future.cancel()
            raise TimeoutError()
        time.sleep(0.05)
    return future.result()


class TestNode(test_framework.Node):
    def __init__(self):
        super().__init__(TEST_NAME)
        self.client = self.create_client(SetRadarRange, "/provizio/set_radar_range")
        self.last_radar_info = None
        self.radar_info_subscription = self.create_subscription(
            RadarInfo,
            "/provizio/radar_info",
            self.on_radar_info,
            qos_profile=self.qos_profile,
        )
        self.start_thread = threading.Thread(target=self.start_tests)
        self.start_thread.start()

    def __del__(self):
        try:
            self.start_thread.join()
        except:
            print(
                f"{TEST_NAME}: Failed to join the tests thread",
                flush=True,
            )

    def on_radar_info(self, msg):
        if msg.header.frame_id == RADAR_FRAME_ID:
            self.last_radar_info = msg

    def fail_with_message(self, error_message):
        print(
            f"{TEST_NAME}: {error_message}",
            flush=True,
        )
        return self.fail()

    def requesting(self, message):
        self.request_time = time.time()
        report(message)

    def got_response(self):
        report(f"Response received in {time.time() - self.request_time} sec")

    def check_response(self, response, expected_range, expected_success):
        if not self.check_value(
            "response.actual_range", response.actual_range, expected_range
        ):
            return False
        if not self.check_value("response.success", response.success, expected_success):
            return False
        # The UDP API doesn't expose the radar's supported ranges
        if not self.check_value(
            "response.supported_ranges", list(response.supported_ranges), []
        ):
            return False
        if expected_success:
            if not self.check_value(
                "response.error_message (empty on success)", response.error_message, ""
            ):
                return False
        elif not response.error_message:
            self.fail_with_message("Expected a non-empty error_message on failure")
            return False
        return True

    def start_tests(self):
        for i in range(WAIT_FOR_SERVICE_RETRIES):
            if self.client.wait_for_service(WAIT_FOR_SERVICE_TIMEOUT):
                report("Service available, starting tests...")
                try:
                    if (
                        self.test_invalid_ranges()
                        and self.test_serial_number_only()
                        and self.test_same_range()
                        and self.test_same_range()  # Yep, the test is done twice to make sure the quick-set logic is applied
                        and self.test_ok_slow()
                        and self.test_ok_fast()
                        and self.test_fail()
                        and self.test_drop()
                        and self.test_concurrent_requests()
                        and self.test_radar_reached_last_range()
                    ):
                        report("All good")
                        self.succeed()
                except Exception as e:
                    self.fail_with_message(f"Exception {type(e).__name__}: {e}")
                break
            else:
                if i == WAIT_FOR_SERVICE_RETRIES - 1:
                    self.fail_with_message("Timeout waiting for the service")

    def test_invalid_ranges(self):
        # A target_range of UNKNOWN_RANGE must be refused rather than matched against a cache that doesn't
        # know the radar's range yet and reported as set. Addressed to UNSEEN_FRAME_ID so the cache is
        # certain to be in that state, at least in the run without a frame_id filter (with one, the node
        # uses its own frame_id instead).
        for target_range in INVALID_RANGES:
            self.requesting(f"Setting invalid range {target_range}...")

            request = SetRadarRange.Request()
            request.header.frame_id = UNSEEN_FRAME_ID
            request.target_range = target_range

            response = result_with_timeout(self.client.call_async(request))
            self.got_response()

            # Refused without a round-trip, so actual_range is whatever the wrapper knows so far
            if not self.check_value(
                "response.actual_range",
                response.actual_range,
                [RadarInfo.UNKNOWN_RANGE, SET_RADAR_RANGE_START_RANGE],
                multiple_options=True,
            ):
                return False
            if not self.check_value("response.success", response.success, False):
                return False
            if not response.error_message:
                self.fail_with_message("Expected a non-empty error_message on failure")
                return False

        self.successful_messages += 1
        return True

    def test_serial_number_only(self):
        # The UDP API can't address a radar by serial_number. Without a frame_id, the only address left is
        # "any radar", so the node must refuse rather than change the range of every radar when the caller
        # asked for one. If it did send it, the synthetic radar would see an unexpected radar_position_id
        # and end the run. With a frame_id filter the node has a radar to address, its own, and goes ahead.
        self.requesting("Setting the range by serial_number alone...")

        request = SetRadarRange.Request()
        request.header.frame_id = ""
        request.serial_number = "test_set_radar_range_serial_number"
        request.target_range = SET_RADAR_RANGE_START_RANGE

        response = result_with_timeout(self.client.call_async(request))
        self.got_response()

        if response.success:
            # The node addressed its own frame_id's radar, which is already at the requested range
            if not self.check_response(response, request.target_range, expected_success=True):
                return False
        elif not self.check_response(
            response, RadarInfo.UNKNOWN_RANGE, expected_success=False
        ):
            return False

        self.successful_messages += 1
        return True

    def test_same_range(self):
        self.requesting("Setting same range...")

        request = SetRadarRange.Request()
        request.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request.target_range = SET_RADAR_RANGE_START_RANGE

        response = result_with_timeout(self.client.call_async(request))
        self.got_response()

        if not self.check_response(response, request.target_range, expected_success=True):
            return False

        self.successful_messages += 1
        return True

    def test_ok_fast(self):
        self.requesting("Setting range fast...")

        request = SetRadarRange.Request()
        request.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request.target_range = SET_RANGE_OK_FAST

        response = result_with_timeout(self.client.call_async(request))
        self.got_response()

        if not self.check_response(response, request.target_range, expected_success=True):
            return False

        self.successful_messages += 1
        return True

    def test_ok_slow(self):
        self.requesting("Setting range slow...")

        request = SetRadarRange.Request()
        request.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request.target_range = SET_RANGE_OK_SLOW

        response = result_with_timeout(
            self.client.call_async(request), timeout=TIMEOUT_SEC_LONG
        )
        self.got_response()

        if not self.check_response(response, request.target_range, expected_success=True):
            return False

        self.successful_messages += 1
        return True

    def test_fail(self):
        self.requesting("Setting range to fail...")

        previous_test_range = SET_RANGE_OK_FAST

        request = SetRadarRange.Request()
        request.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request.target_range = SET_RANGE_FAIL

        response = result_with_timeout(
            self.client.call_async(request), timeout=TIMEOUT_SEC_LONG
        )
        self.got_response()

        if not self.check_response(
            response, previous_test_range, expected_success=False
        ):
            return False

        self.successful_messages += 1
        return True

    def test_drop(self):
        self.requesting("Setting range to drop...")

        previous_test_range = SET_RANGE_OK_FAST

        request = SetRadarRange.Request()
        request.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request.target_range = SET_RANGE_DROP

        response = result_with_timeout(
            self.client.call_async(request), timeout=TIMEOUT_SEC_LONG
        )
        self.got_response()

        if not self.check_response(
            response, previous_test_range, expected_success=False
        ):
            return False

        self.successful_messages += 1
        return True

    def test_concurrent_requests(self):
        self.requesting("Setting ranges concurrently...")

        request1 = SetRadarRange.Request()
        request1.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request1.target_range = SET_RANGE_OK_SLOW

        request2 = SetRadarRange.Request()
        request2.header.frame_id = f"provizio_radar_{RADAR_POSITION_ID}"
        request2.target_range = SET_RANGE_OK_FAST

        future1 = self.client.call_async(request1)
        future2 = self.client.call_async(request2)

        response1 = result_with_timeout(future1, timeout=TIMEOUT_SEC_LONG)
        self.got_response()

        response2 = result_with_timeout(future2)
        self.got_response()

        if not self.check_response(response1, request1.target_range, expected_success=True):
            return False
        if not self.check_response(response2, request2.target_range, expected_success=True):
            return False

        self.successful_messages += 1
        return True

    def test_radar_reached_last_range(self):
        # test_concurrent_requests only checks what the node answered. This checks what the radar did. The
        # second request asks for the range the radar was at before the first one. If the node answered it
        # from a range cache that hadn't caught up with the first request yet, it reported success without
        # the request ever reaching the radar, which then stays at the first request's range.
        expected_range = SET_RANGE_OK_FAST
        self.requesting(f"Checking the radar reports range {expected_range}...")

        # Wait out the synthetic radar's stale reports first: right after a slow change it keeps reporting
        # the previous range for a while, as a real radar's reports do, and the previous range is
        # exactly the expected one here. Accepting the first report that matches would accept that
        # stale one even when the radar never left the first request's range. So: wait past it, then
        # take the next report as the radar's settled range.
        time.sleep(STALE_REPORT_WAIT_SEC)
        self.last_radar_info = None
        deadline = time.time() + TIMEOUT_SEC
        while self.last_radar_info is None and time.time() < deadline:
            time.sleep(0.05)
        self.got_response()

        radar_info = self.last_radar_info
        if radar_info is None:
            self.fail_with_message("No radar_info received")
            return False
        if not self.check_value(
            "radar_info.current_range", radar_info.current_range, expected_range
        ):
            return False

        self.successful_messages += 1
        return True


def main(args=None):
    return test_framework.run(
        test_name=TEST_NAME,
        synthetic_data_udp_args=[
            "--set_radar_range",
            f"--radar_position_id={RADAR_POSITION_ID}",
            f"--radar_pc_port_number={RADAR_PC_PORT_NUMBER}",
            f"--set_radar_range_port_number={SET_RANGE_PORT_NUMBER}",
        ],
        node_type=TestNode,
        timeout_sec=TOTAL_TEST_TIMEOUT,
        rclpy_args=args,
        node_args=[
            ["point_clouds_udp_port", RADAR_PC_PORT_NUMBER],
            ["set_range_udp_port", SET_RANGE_PORT_NUMBER],
            ["set_range_ip_address", SET_RANGE_IP_ADDRESS],
        ],
        frame_id_filters_success=[None, f"provizio_radar_{RADAR_POSITION_ID}"],
        # Pointless testing for a failure on mismatched frame_id, as the service doesn't filter out received requests by design
    )


if __name__ == "__main__":
    main()
