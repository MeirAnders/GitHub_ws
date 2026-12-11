"""参数 schema / clamp / ROS 映射的纯 Python 单测（不依赖 rclpy）。"""

import unittest

from fishbot_panel import params


class ParamsTest(unittest.TestCase):
    def test_defaults_match_chapter8_yaml(self):
        planner = params.default_values("planner")
        self.assertEqual(planner["interpolation_resolution"], 0.05)
        self.assertEqual(planner["heuristic_weight"], 1.0)
        self.assertEqual(planner["cost_weight"], 2.0)
        self.assertTrue(planner["allow_unknown"])
        self.assertTrue(planner["use_los_shortcut"])
        self.assertEqual(planner["max_iterations"], 500000)

        speed = params.default_values("speed")
        self.assertEqual(speed["max_vel_x"], 0.26)
        self.assertEqual(speed["max_vel_theta"], 1.0)
        self.assertEqual(speed["speed_scale"], 1.0)

    def test_clamp_and_round(self):
        self.assertEqual(params.coerce_value("planner", "heuristic_weight", 9.0), 3.0)
        self.assertEqual(params.coerce_value("planner", "cost_weight", -5), 0.0)
        self.assertEqual(params.coerce_value("speed", "max_vel_x", 0.999), 0.60)
        self.assertEqual(params.coerce_value("planner", "max_iterations", 123), 10000)

    def test_bool_parsing(self):
        self.assertFalse(params.coerce_value("planner", "allow_unknown", "false"))
        self.assertTrue(params.coerce_value("planner", "allow_unknown", "1"))
        self.assertFalse(params.coerce_value("planner", "use_los_shortcut", 0))

    def test_invalid_values(self):
        with self.assertRaises(ValueError):
            params.coerce_value("planner", "heuristic_weight", float("nan"))
        with self.assertRaises(ValueError):
            params.coerce_value("planner", "heuristic_weight", "abc")
        with self.assertRaises(ValueError):
            params.coerce_value("planner", "no_such_param", 1)

    def test_ros_name_mapping(self):
        mapping = params.controller_ros_params(params.default_values("speed"))
        self.assertEqual(mapping["FollowPath.max_vel_x"], 0.26)
        self.assertEqual(mapping["FollowPath.decel_lim_x"], -2.5)
        self.assertEqual(mapping["FollowPath.max_vel_theta"], 1.0)

        smooth = params.smoother_ros_params(params.default_values("speed"))
        self.assertEqual(smooth["max_velocity"], [0.26, 0.0, 1.0])
        self.assertEqual(smooth["min_velocity"], [-0.26, 0.0, -1.0])

        planner = params.planner_ros_params({"cost_weight": 3.2})
        self.assertEqual(planner, {"GridBased.cost_weight": 3.2})

    def test_effective_limits_use_scale(self):
        values = params.default_values("speed")
        values["speed_scale"] = 0.5
        limits = params.effective_limits(values)
        self.assertAlmostEqual(limits["max_vel_x"], 0.13)
        self.assertAlmostEqual(limits["max_vel_theta"], 0.5)
        self.assertAlmostEqual(limits["acc_lim_x"], 1.25)

    def test_schema_shape(self):
        schema = params.schema_payload()
        ids = [group["id"] for group in schema["groups"]]
        self.assertEqual(ids, ["planner", "speed"])
        self.assertEqual(len(schema["groups"][0]["params"]), 6)
        self.assertEqual(len(schema["groups"][1]["params"]), 5)


if __name__ == "__main__":
    unittest.main()
