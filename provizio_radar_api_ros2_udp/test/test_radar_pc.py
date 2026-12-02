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

from sensor_msgs.msg import PointCloud2
import test_framework

TIMEOUT_SEC = 8.0
MAX_MESSAGE_AGE = 0.5
RADAR_PC_PORT_NUMBER = 17701
TEST_NAME = "test_radar_pc"
RADAR_POSITION_ID = 10
EXPECTED_POINTS = "[Point(x=0.1, y=0.2, z=0.3, radar_relative_radial_velocity=0.4, signal_to_noise_ratio=0.5, ground_relative_radial_velocity=0.6), Point(x=1.0, y=2.0, z=3.0, radar_relative_radial_velocity=4.0, signal_to_noise_ratio=5.0, ground_relative_radial_velocity=nan)]"
EXPECTED_POINTS_NP = "[Point(x=np.float32(0.1), y=np.float32(0.2), z=np.float32(0.3), radar_relative_radial_velocity=np.float32(0.4), signal_to_noise_ratio=np.float32(0.5), ground_relative_radial_velocity=np.float32(0.6)), Point(x=np.float32(1.0), y=np.float32(2.0), z=np.float32(3.0), radar_relative_radial_velocity=np.float32(4.0), signal_to_noise_ratio=np.float32(5.0), ground_relative_radial_velocity=np.float32(nan))]"
NUM_MESSAGES_NEEDED = 10


class TestNode(test_framework.Node):
    def __init__(self):
        super().__init__(TEST_NAME)
        self.subscription = self.create_subscription(
            PointCloud2,
            "/provizio/radar_point_cloud",
            self.listener_callback,
            qos_profile=self.qos_profile,
        )

    def listener_callback(self, msg):
        if msg.header.frame_id != f"provizio_radar_{RADAR_POSITION_ID}":
            # Something else received, we want another frame_id
            print(
                f"{TEST_NAME}: Unexpected frame_id message received: {msg.header.frame_id}"
            )
            return

        self.total_messages += 1
        if self.done:
            # Don't overwrite the result
            return

        self.check_age(msg.header, MAX_MESSAGE_AGE)

        # One of the synthetic points has a NaN ground_relative_radial_velocity, so the cloud isn't dense
        self.check_value("is_dense", msg.is_dense, False)
        points = test_framework.read_points_list(msg)
        self.check_value(
            "points",
            str(points),
            [EXPECTED_POINTS, EXPECTED_POINTS_NP],
            multiple_options=True,
        )

        self.message_checked(NUM_MESSAGES_NEEDED)


def main(args=None):
    return test_framework.run(
        test_name=TEST_NAME,
        synthetic_data_udp_args=[
            "--radar_pc",
            f"--radar_position_id={RADAR_POSITION_ID}",
            f"--radar_pc_port_number={RADAR_PC_PORT_NUMBER}",
        ],
        node_type=TestNode,
        timeout_sec=TIMEOUT_SEC,
        rclpy_args=args,
        node_args=[["point_clouds_udp_port", RADAR_PC_PORT_NUMBER]],
        frame_id_filters_success=[None, f"provizio_radar_{RADAR_POSITION_ID}"],
        frame_id_filters_failure=["provizio_radar_front_left"],
    )


if __name__ == "__main__":
    main()
