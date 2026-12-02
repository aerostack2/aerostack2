# Copyright 2024 Universidad Politécnica de Madrid
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Universidad Politécnica de Madrid nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
"""test_models.py."""
import unittest

from as2_gazebo_assets.models.drone import Drone, OdometryDrift
from as2_gazebo_assets.models.object import Object
from as2_gazebo_assets.models.payload import Payload
from as2_gazebo_assets.world import create_multiple_request, rpy_to_quaternion, World


def get_world(name, drones=[], objects=[]):
    """Build a World."""
    return World(world_name=name, drones=drones, objects=objects)


def get_drone(name, model, xyz=[0, 0, 0], rpy=[0, 0, 0], flight_time=0, payload=[]):
    """Build a Drone."""
    return Drone(model_name=name, model_type=model, xyz=xyz, rpy=rpy,
                 flight_time=flight_time, payload=payload)


def get_payload(name, model, xyz=[0, 0, 0], rpy=[0, 0, 0], payload=None):
    """Build a Payload."""
    return Payload(model_name=name, model_type=model, xyz=xyz, rpy=rpy, payload=payload)


def get_object(name, model, xyz=[0, 0, 0], rpy=[0, 0, 0], joints=[], object_bridges=[],
               tf_broadcaster=False, use_sim_time=True):
    """Build a Object."""
    return Object(model_name=name, model_type=model, xyz=xyz, rpy=rpy, joints=joints,
                  object_bridges=object_bridges, tf_broadcaster=tf_broadcaster,
                  use_sim_time=use_sim_time)


class Tester(unittest.TestCase):
    """Tester."""

    def test_empty_world(self):
        """Test an empty world."""
        empty_world_json = """
        {
            "world_name": "empty"
        }
        """
        world = World.parse_raw(empty_world_json)
        self.assertEqual(get_world(name='empty'), world)

    def test_one_drone_world(self):
        """Test world with a drone."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
            {
                "model_type": "quadrotor_base",
                "model_name": "drone_sim_0",
                "xyz": [ 0.0, 0.0, 0.2 ],
                "rpy": [ 0, 0, 1.57 ],
                "flight_time": 60,
                "payload": [
                    {
                        "model_name": "front_camera",
                        "model_type": "hd_camera",
                        "xyz": [0.1, 0.2, 0.3]
                    },
                    {
                        "model_name": "lidar_0",
                        "model_type": "lidar_3d",
                        "rpy": [ 0.0, 0.0, 1.57 ]
                    }
                ]
            }
            ]
        }
        """
        world = World.parse_raw(world_json)
        same_world = get_world('empty',
                               drones=[
                                   get_drone(name='drone_sim_0',
                                             model='quadrotor_base',
                                             xyz=[0, 0, 0.2],
                                             rpy=[0, 0, 1.57],
                                             flight_time=60,
                                             payload=[
                                                 get_payload(name='front_camera',
                                                             model='hd_camera',
                                                             xyz=[0.1, 0.2, 0.3]),
                                                 get_payload(name='lidar_0', model='lidar_3d',
                                                             rpy=[0.0, 0.0, 1.57]),
                                             ]),
                               ]
                               )
        self.assertEqual(world, same_world)

    def test_multi_drone_world(self):
        """Test world with several drones."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
            {
                "model_type": "quadrotor_base",
                "model_name": "drone_sim_0",
                "xyz": [ 0.0, 0.0, 0.2 ]
            },
            {
                "model_type": "quadrotor_base",
                "model_name": "drone_sim_1",
                "xyz": [ 2.0, 0.0, 0.2 ]
            },
            {
                "model_type": "quadrotor_base",
                "model_name": "drone_sim_2",
                "xyz": [ 4.0, 0.0, 0.2 ]
            },
            {
                "model_type": "hexrotor_base",
                "model_name": "drone_sim_3",
                "xyz": [ 6.0, 0.0, 0.2 ]
            }
            ]
        }
        """
        world = World.parse_raw(world_json)
        same_world = get_world('empty',
                               drones=[
                                   get_drone(name='drone_sim_0',
                                             model='quadrotor_base',
                                             xyz=[0, 0, 0.2]),
                                   get_drone(name='drone_sim_1',
                                             model='quadrotor_base',
                                             xyz=[2, 0, 0.2]),
                                   get_drone(name='drone_sim_2',
                                             model='quadrotor_base',
                                             xyz=[4, 0, 0.2]),
                                   get_drone(name='drone_sim_3',
                                             model='hexrotor_base',
                                             xyz=[6, 0, 0.2])
                               ])
        self.assertEqual(world, same_world)

    def test_drone_and_object_world(self):
        """Test world with a drone and an object."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
            {
                "model_name": "drone_sim_0",
                "model_type": "quadrotor_base"
            }
            ],
            "objects": [
                {
                    "model_name": "gate_0",
                    "model_type": "aruco_gate_1",
                    "xyz": [ 5.0, 5.0, 0.3 ],
                    "rpy": [ 0.0, 0.0, -1.57 ],
                    "object_bridges": ["pose"]
                }
            ]
        }
        """
        world = World.parse_raw(world_json)
        same_world = get_world(
            'empty',
            drones=[get_drone(name='drone_sim_0', model='quadrotor_base')],
            objects=[
                get_object(
                    name='gate_0',
                    model='aruco_gate_1',
                    xyz=[5.0, 5.0, 0.3],
                    rpy=[0.0, 0.0, -1.57],
                    object_bridges=['pose'],
                )
            ],
        )
        print(same_world.json())
        print(world.json())
        self.assertEqual(world, same_world)

    def test_gimbaled_sensor_world(self):
        """Test a world with a drone and a gimbaled sensor."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
                {
                    "model_type": "quadrotor_base",
                    "model_name": "drone0",
                    "xyz": [
                        -2.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": "gimbal",
                            "model_type": "gimbal_speed",
                            "payload": {
                                "model_name": "hd_camera",
                                "model_type": "hd_camera"
                            }
                        }
                    ]
                }
            ]
        }
        """
        world = World.parse_raw(world_json)
        same_world = get_world(
            'empty',
            drones=[
                get_drone(
                    name='drone0',
                    model='quadrotor_base',
                    xyz=[-2.0, 0.0, 0.3],
                    rpy=[0, 0, 0],
                    flight_time=60,
                    payload=[
                        get_payload(
                            name='gimbal',
                            model='gimbal_speed',
                            payload=get_payload(
                                name='hd_camera', model='hd_camera'),
                        )
                    ],
                )
            ],
        )
        self.assertEqual(world, same_world)

    def test_multi_drone_gimbaled_sensor_world(self):
        """Test a world with multiple drones and every drone with a gimbal."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
                {
                    "model_type": "quadrotor_base",
                    "model_name": "drone0",
                    "xyz": [
                        -2.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": "hd_camera2",
                            "model_type": "hd_camera"
                        },
                        {
                            "model_name": "gimbal",
                            "model_type": "gimbal_speed",
                            "payload": {
                                "model_name": "hd_camera",
                                "model_type": "hd_camera"
                            }
                        }
                    ]
                },
                {
                    "model_type": "quadrotor_base",
                    "model_name": "drone1",
                    "xyz": [
                        2.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": "hd_camera2",
                            "model_type": "hd_camera"
                        },
                        {
                            "model_name": "gimbal",
                            "model_type": "gimbal_speed",
                            "payload": {
                                "model_name": "hd_camera",
                                "model_type": "hd_camera"
                            }
                        }
                    ]
                },
                {
                    "model_type": "quadrotor_base",
                    "model_name": "drone2",
                    "xyz": [
                        0.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": "hd_camera2",
                            "model_type": "hd_camera"
                        },
                        {
                            "model_name": "gimbal",
                            "model_type": "gimbal_position",
                            "xyz": [
                                0.0,
                                0.0,
                                0.0
                            ],
                            "rpy": [
                                0.0,
                                0.0,
                                0.0
                            ],
                            "payload": {
                                "model_name": "hd_camera",
                                "model_type": "hd_camera",
                                "xyz": [
                                    0.0,
                                    0.0,
                                    0.0
                                ],
                                "rpy": [
                                    0.0,
                                    0.0,
                                    0.0
                                ]
                            }
                        }
                    ]
                }
            ]
        }
        """
        world = World.parse_raw(world_json)
        same_world = get_world(
            'empty',
            drones=[
                get_drone(
                    name='drone0',
                    model='quadrotor_base',
                    xyz=[-2.0, 0.0, 0.3],
                    rpy=[0, 0, 0],
                    flight_time=60,
                    payload=[
                        get_payload(name='hd_camera2', model='hd_camera'),
                        get_payload(
                            name='gimbal',
                            model='gimbal_speed',
                            payload=get_payload(
                                name='hd_camera', model='hd_camera'),
                        ),
                    ],
                ),
                get_drone(
                    name='drone1',
                    model='quadrotor_base',
                    xyz=[2.0, 0.0, 0.3],
                    rpy=[0, 0, 0],
                    flight_time=60,
                    payload=[
                        get_payload(name='hd_camera2', model='hd_camera'),
                        get_payload(
                            name='gimbal',
                            model='gimbal_speed',
                            payload=get_payload(
                                name='hd_camera', model='hd_camera'),
                        ),
                    ],
                ),
                get_drone(
                    name='drone2',
                    model='quadrotor_base',
                    xyz=[0.0, 0.0, 0.3],
                    rpy=[0, 0, 0],
                    flight_time=60,
                    payload=[
                        get_payload(name='hd_camera2', model='hd_camera'),
                        get_payload(
                            name='gimbal',
                            model='gimbal_position',
                            xyz=[0, 0, 0],
                            rpy=[0, 0, 0],
                            payload=get_payload(
                                name='hd_camera',
                                model='hd_camera',
                                xyz=[0, 0, 0],
                                rpy=[0, 0, 0],
                            ),
                        ),
                    ],
                ),
            ],
        )
        self.assertEqual(world, same_world)

    def test_incorrect_gimbaled_sensor_world(self):
        """Test a world with a drone and a gimbaled sensor."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
                {
                    "model_type": "quadrotor_base",
                    "model_name": "drone0",
                    "xyz": [
                        -2.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": "gimbal",
                            "model_type": "hd_camera",
                            "payload": {
                                "model_name": "hd_camera",
                                "model_type": "hd_camera"
                            }
                        }
                    ]
                }
            ]
        }
        """
        with self.assertRaises(ValueError):
            World.parse_raw(world_json)

    def test_empty_gimbal_world(self):
        """Test a world with a drone and a gimbaled sensor."""
        world_json = """
        {
            "world_name": 'empty',
            "drones": [
                {
                    "model_type": 'quadrotor_base',
                    "model_name": 'drone0',
                    "xyz": [
                        -2.0,
                        0.0,
                        0.3
                    ],
                    "rpy": [
                        0,
                        0,
                        0.0
                    ],
                    "flight_time": 60,
                    "payload": [
                        {
                            "model_name": 'gimbal',
                            "model_type": 'gimbal_speed'
                        }
                    ]
                }
            ]
        }
        """
        with self.assertRaises(ValueError):
            World.parse_raw(world_json)

    def test_drone_without_odometry_drift(self):
        """Test that drifting odometry is off unless configured."""
        drone = get_drone(name='drone0', model='quadrotor_base')
        self.assertIsNone(drone.odometry_drift)
        bridges, _ = drone.bridges('empty')
        gz_topics = [bridge.gz_topic for bridge in bridges]
        self.assertNotIn('/model/drone0/odometry_drift', gz_topics)

    def test_drone_with_odometry_drift(self):
        """Test a drone with drifting odometry."""
        world_json = """
        {
            "world_name": "empty",
            "drones": [
            {
                "model_type": "quadrotor_base",
                "model_name": "drone0",
                "odometry_drift": {
                    "linear_velocity_noise": 0.05,
                    "scale_error": 0.01,
                    "seed": 3,
                    "drift_vertical": false,
                    "drift_start": "takeoff"
                }
            }
            ]
        }
        """
        world = World.parse_raw(world_json)
        drift = world.drones[0].odometry_drift
        self.assertEqual(drift, OdometryDrift(linear_velocity_noise=0.05, scale_error=0.01,
                                              seed=3, drift_vertical=False,
                                              drift_start='takeoff'))
        self.assertTrue(drift.drift_horizontal)
        self.assertTrue(drift.drift_yaw)
        self.assertEqual(drift.yaw_rate_noise, OdometryDrift().yaw_rate_noise)

        bridges, _ = world.drones[0].bridges('empty')
        odom = [b for b in bridges if b.gz_topic == '/model/drone0/odometry_drift']
        self.assertEqual(len(odom), 1)
        self.assertEqual(odom[0].ros_topic, 'sensor_measurements/odom')
        self.assertEqual(odom[0].ros_type, 'nav_msgs/msg/Odometry')

    def test_odometry_drift_rejects_unknown_start(self):
        """Test that drift_start only accepts simulation or takeoff."""
        with self.assertRaises(ValueError):
            OdometryDrift(drift_start='landing')

    def test_static_object_has_no_bridges(self):
        """Test that a static object has nothing to bridge."""
        # No joints, no object bridges and no tf broadcaster: object_bridges.py
        # must not start a parameter_bridge for such an object.
        obj = get_object(name='aruco0', model='aruco')
        bridges, custom_bridges = obj.bridges('empty')
        self.assertEqual(bridges, [])
        self.assertEqual(custom_bridges, [])

    def test_object_with_pose_bridge(self):
        """Test that an object with a pose bridge keeps it."""
        obj = get_object(name='gate_0', model='aruco_gate_1', object_bridges=['pose'])
        bridges, custom_bridges = obj.bridges('empty')
        self.assertEqual(len(bridges), 1)
        self.assertEqual(bridges[0].gz_topic, '/model/gate_0/pose')
        self.assertEqual(custom_bridges, [])

    def test_rpy_to_quaternion(self):
        """Test roll, pitch, yaw to quaternion conversion."""
        import math
        half = math.sqrt(2.0) / 2.0

        def assert_quaternion(rpy, expected):
            """Assert a quaternion matches the expected values."""
            result = rpy_to_quaternion(rpy)
            for got, want in zip(result, expected):
                self.assertAlmostEqual(got, want)

        assert_quaternion([0, 0, 0], (0.0, 0.0, 0.0, 1.0))
        assert_quaternion([0, 0, math.pi / 2], (0.0, 0.0, half, half))
        assert_quaternion([math.pi / 2, 0, 0], (half, 0.0, 0.0, half))
        assert_quaternion([0, math.pi / 2, 0], (0.0, half, 0.0, half))
        x, y, z, w = rpy_to_quaternion([0.3, -0.5, 1.57])
        self.assertAlmostEqual(x * x + y * y + z * z + w * w, 1.0)

    def test_create_multiple_request_without_objects(self):
        """Test that a world without objects has an empty spawn request."""
        world = get_world('empty')
        self.assertEqual(create_multiple_request(world), '')

    def test_create_multiple_request_many_objects(self):
        """Test that many objects spawn with a single batch request."""
        objects = [
            get_object(name=f'aruco{i}', model='aruco', xyz=[float(i), -float(i), 0.0],
                       rpy=[0.0, 0.0, 1.57] if i == 0 else [0.0, 0.0, 0.0])
            for i in range(50)
        ]
        world = get_world('empty', objects=objects)
        request = create_multiple_request(world)
        self.assertEqual(request.count('data {'), 50)
        self.assertIn('name: "aruco0"', request)
        self.assertIn('name: "aruco49"', request)
        self.assertIn('aruco/aruco.sdf"', request)
        self.assertIn('allow_renaming: false', request)
        self.assertIn('position { x: 0.0 y: 0.0 z: 0.0 }', request)
        x, y, z, w = rpy_to_quaternion([0.0, 0.0, 1.57])
        self.assertIn(f'orientation {{ x: {x!r} y: {y!r} z: {z!r} w: {w!r} }}', request)


if __name__ == '__main__':
    unittest.main()
