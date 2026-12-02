#!/usr/bin/python3

# Copyright 2026 Provizio Ltd.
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
RADAR_PC_PORT_NUMBER = 17705
TEST_NAME = "test_entities_radar"
RADAR_POSITION_ID = 12
# Same content as the DDS radar entities (the UDP driver re-emits the quaternion as (x, y, z, w)).
EXPECTED_ENTITIES = "[Entity(entity_id=np.uint32(1), entity_class=np.uint8(2), x=np.float32(3.3), y=np.float32(4.4), z=np.float32(5.5), radar_relative_radial_velocity=np.float32(6.6), ground_relative_radial_velocity=np.float32(7.7), orientation_0=np.float32(8.8), orientation_1=np.float32(9.9), orientation_2=np.float32(10.1), orientation_3=np.float32(11.11), size_0=np.float32(12.12), size_1=np.float32(13.13), size_2=np.float32(14.14), entity_confidence=np.uint8(15), entity_class_confidence=np.uint8(16)), Entity(entity_id=np.uint32(101), entity_class=np.uint8(102), x=np.float32(-3.3), y=np.float32(-4.4), z=np.float32(-5.5), radar_relative_radial_velocity=np.float32(-6.6), ground_relative_radial_velocity=np.float32(-7.7), orientation_0=np.float32(-8.8), orientation_1=np.float32(-9.9), orientation_2=np.float32(-10.1), orientation_3=np.float32(-11.11), size_0=np.float32(-12.12), size_1=np.float32(-13.13), size_2=np.float32(-14.14), entity_confidence=np.uint8(115), entity_class_confidence=np.uint8(116))]"
EXPECTED_ENTITIES_NP = "[Entity(entity_id=1, entity_class=2, x=3.3, y=4.4, z=5.5, radar_relative_radial_velocity=6.6, ground_relative_radial_velocity=7.7, orientation_0=8.8, orientation_1=9.9, orientation_2=10.1, orientation_3=11.11, size_0=12.12, size_1=13.13, size_2=14.14, entity_confidence=15, entity_class_confidence=16), Entity(entity_id=101, entity_class=102, x=-3.3, y=-4.4, z=-5.5, radar_relative_radial_velocity=-6.6, ground_relative_radial_velocity=-7.7, orientation_0=-8.8, orientation_1=-9.9, orientation_2=-10.1, orientation_3=-11.11, size_0=-12.12, size_1=-13.13, size_2=-14.14, entity_confidence=115, entity_class_confidence=116)]"
NUM_MESSAGES_NEEDED = 10


class TestNode(test_framework.Node):
    def __init__(self):
        super().__init__(TEST_NAME)
        self.subscription = self.create_subscription(
            PointCloud2,
            "/provizio/entities/radar",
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
        # Every synthetic entity value is finite, so the cloud is dense
        self.check_value("is_dense", msg.is_dense, True)

        entities = test_framework.read_points_list(msg, tuple_name="Entity")
        self.check_value(
            "entities",
            str(entities),
            [EXPECTED_ENTITIES, EXPECTED_ENTITIES_NP],
            multiple_options=True,
        )

        self.message_checked(NUM_MESSAGES_NEEDED)


def main(args=None):
    return test_framework.run(
        test_name=TEST_NAME,
        synthetic_data_udp_args=[
            "--radar_entities",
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
