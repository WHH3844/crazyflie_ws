"""Unit tests for the cached ROS mission visualization scene."""

from types import SimpleNamespace

from builtin_interfaces.msg import Time
import pytest

from crazyflie_bi_apf_rrt import visualization


class _PublishedTopic:
    def __init__(self, message_type, topic, qos):
        self.message_type = message_type
        self.topic = topic
        self.qos = qos
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Now:
    def __init__(self, sequence):
        self.sequence = sequence

    def to_msg(self):
        return Time(sec=self.sequence)


class _Clock:
    def __init__(self):
        self.sequence = 0

    def now(self):
        self.sequence += 1
        return _Now(self.sequence)


class _Node:
    def __init__(self):
        self.clock = _Clock()
        self.publishers = {}

    def get_clock(self):
        return self.clock

    def create_publisher(self, message_type, topic, qos):
        publisher = _PublishedTopic(message_type, topic, qos)
        self.publishers[topic] = publisher
        return publisher


class _StaticTransformBroadcaster:
    instances = []

    def __init__(self, node):
        self.node = node
        self.transforms = []
        self.__class__.instances.append(self)

    def sendTransform(self, transforms):
        self.transforms.append(transforms)


@pytest.fixture
def visualizer(monkeypatch):
    _StaticTransformBroadcaster.instances.clear()
    monkeypatch.setattr(
        visualization,
        "StaticTransformBroadcaster",
        _StaticTransformBroadcaster,
    )
    node = _Node()
    result = visualization.MissionVisualizer(node)
    return node, result


def _latest_markers(node):
    return node.publishers[
        "/bi_apf_rrt/mission_markers"
    ].messages[-1].markers


def _xyz(point):
    return point.x, point.y, point.z


def _rgba(marker):
    return (
        marker.color.r,
        marker.color.g,
        marker.color.b,
        marker.color.a,
    )


def test_legacy_publish_api_uses_stable_centroid_topics_and_line(visualizer):
    node, display = visualizer

    display.publish_path(
        [[0.0, 0.0], [0.5, 0.2], [1.0, 0.0]],
        flight_height=0.6,
    )

    assert set(node.publishers) == {
        "/bi_apf_rrt/mission_markers",
        "/bi_apf_rrt/centroid_path",
    }
    path = node.publishers["/bi_apf_rrt/centroid_path"].messages[-1]
    assert path.header.frame_id == "world"
    assert [
        _xyz(pose.pose.position) for pose in path.poses
    ] == [
        (0.0, 0.0, 0.6),
        (0.5, 0.2, 0.6),
        (1.0, 0.0, 0.6),
    ]
    by_namespace = {marker.ns: marker for marker in _latest_markers(node)}
    assert by_namespace["planned_waypoints"].type == (
        visualization.Marker.SPHERE_LIST
    )
    centroid_line = by_namespace["planned_centroid_path"]
    assert centroid_line.type == visualization.Marker.LINE_STRIP
    assert [_xyz(point) for point in centroid_line.points] == [
        (0.0, 0.0, 0.6),
        (0.5, 0.2, 0.6),
        (1.0, 0.0, 0.6),
    ]


def test_custom_legacy_topics_and_obstacle_api_remain_supported(
    monkeypatch,
):
    _StaticTransformBroadcaster.instances.clear()
    monkeypatch.setattr(
        visualization,
        "StaticTransformBroadcaster",
        _StaticTransformBroadcaster,
    )
    node = _Node()
    display = visualization.MissionVisualizer(
        node, "map", "/old/markers", "/old/path"
    )

    display.publish_obstacles(
        [{
            "name": "box 1",
            "center_xyz": [1.0, 2.0, 0.5],
            "size_xyz": [0.2, 0.8, 1.0],
            "yaw": 0.2,
        }]
    )

    assert "/old/markers" in node.publishers
    assert "/old/path" in node.publishers
    markers = node.publishers["/old/markers"].messages[-1].markers
    cube = next(
        marker for marker in markers if marker.ns == "static_obstacles"
    )
    assert cube.type == visualization.Marker.CUBE
    transforms = _StaticTransformBroadcaster.instances[0].transforms[-1]
    assert transforms[0].header.frame_id == "map"
    assert transforms[0].child_frame_id == "obstacle_box_1_fixed"


def test_formation_plan_publishes_individual_paths_and_paper_elements(
    visualizer,
):
    node, display = visualizer
    formation = SimpleNamespace(
        centroids=[
            (0.0, 0.0, 0.5),
            (1.0, 0.0, 0.5),
            (2.0, 0.5, 0.5),
        ],
        targets=[
            {
                "cf1": (0.0, -0.3, 0.5),
                "cf2": (0.0, 0.3, 0.5),
            },
            {
                "cf1": (1.0, -0.2, 0.5),
                "cf2": (1.0, 0.2, 0.5),
            },
            {
                "cf1": (2.0, 0.2, 0.5),
                "cf2": (2.0, 0.8, 0.5),
            },
        ],
    )

    display.publish_formation_plan(formation, approach_index=1)

    for name in ("cf1", "cf2"):
        topic = f"/bi_apf_rrt/planned_paths/{name}"
        assert topic in node.publishers
        path = node.publishers[topic].messages[-1]
        assert len(path.poses) == 3
        assert path.header.frame_id == "world"

    markers = _latest_markers(node)
    planned = [
        marker for marker in markers
        if marker.ns == "planned_vehicle_paths"
    ]
    assert len(planned) == 2
    assert all(
        marker.type == visualization.Marker.LINE_STRIP for marker in planned
    )
    assert _rgba(planned[0]) != _rgba(planned[1])

    landmarks = [
        marker for marker in markers if marker.ns == "mission_landmarks"
    ]
    assert len(landmarks) == 3
    labels = {
        marker.text for marker in markers
        if marker.ns == "mission_landmark_labels"
    }
    assert labels == {"START", "PRE-OBSTACLE", "GOAL"}

    snapshots = [
        marker for marker in markers
        if marker.ns == "formation_snapshot_members"
    ]
    outlines = [
        marker for marker in markers
        if marker.ns == "formation_snapshot_outlines"
    ]
    assert len(snapshots) == 3
    assert len(outlines) == 3
    assert all(len(marker.points) == 2 for marker in snapshots)


def test_stop_visuals_end_at_staging_without_goal_semantics(visualizer):
    node, display = visualizer
    formation = SimpleNamespace(
        centroids=[
            (0.0, 0.0, 0.5),
            (1.0, 0.0, 0.5),
            (2.0, 0.0, 0.5),
        ],
        targets=[
            {"cf1": (0.0, 0.0, 0.5)},
            {"cf1": (1.0, 0.0, 0.5)},
            {"cf1": (2.0, 0.0, 0.5)},
        ],
    )

    display.publish_formation_plan(
        formation,
        approach_index=1,
        mission_kind="stop",
    )

    centroid = node.publishers["/bi_apf_rrt/centroid_path"].messages[-1]
    vehicle = node.publishers[
        "/bi_apf_rrt/planned_paths/cf1"
    ].messages[-1]
    assert len(centroid.poses) == 2
    assert len(vehicle.poses) == 2
    markers = _latest_markers(node)
    landmark_labels = {
        marker.text for marker in markers
        if marker.ns == "mission_landmark_labels"
    }
    snapshot_labels = {
        marker.text for marker in markers
        if marker.ns == "formation_snapshot_labels"
    }
    assert landmark_labels == {"START", "PRE-OBSTACLE"}
    assert snapshot_labels == {"START", "STAGING"}


def test_stop_visuals_require_explicit_staging_index(visualizer):
    node, display = visualizer
    formation = SimpleNamespace(
        centroids=[(0.0, 0.0, 0.5), (1.0, 0.0, 0.5)],
        targets=[
            {"cf1": (0.0, 0.0, 0.5)},
            {"cf1": (1.0, 0.0, 0.5)},
        ],
    )

    with pytest.raises(ValueError, match="requires an approach_index"):
        display.publish_formation_plan(formation, mission_kind="stop")

    assert not node.publishers["/bi_apf_rrt/centroid_path"].messages


def test_actual_sample_can_be_cached_without_live_ros_publication(visualizer):
    node, display = visualizer

    display.record_actual_positions(
        {"cf1": (0.1, 0.2, 0.4)}, publish=False)

    assert display.actual_tracks()["cf1"] == ((0.1, 0.2, 0.4),)
    assert "/bi_apf_rrt/actual_paths/cf1" not in node.publishers
    assert not node.publishers["/bi_apf_rrt/mission_markers"].messages


def test_record_and_update_actual_paths_publish_bounded_colored_traces(
    monkeypatch,
):
    _StaticTransformBroadcaster.instances.clear()
    monkeypatch.setattr(
        visualization,
        "StaticTransformBroadcaster",
        _StaticTransformBroadcaster,
    )
    node = _Node()
    display = visualization.MissionVisualizer(node, max_actual_points=2)

    display.record_actual_positions({
        "cf1": (0.0, 0.0, 0.5),
        "cf2": (0.0, 0.3, 0.5),
    })
    display.record_actual_positions({"cf1": (0.5, 0.0, 0.5)})
    display.record_actual_positions({"cf1": (1.0, 0.1, 0.5)})

    cf1_topic = "/bi_apf_rrt/actual_paths/cf1"
    cf2_topic = "/bi_apf_rrt/actual_paths/cf2"
    assert cf1_topic in node.publishers
    assert cf2_topic in node.publishers
    cf1_path = node.publishers[cf1_topic].messages[-1]
    assert [_xyz(pose.pose.position) for pose in cf1_path.poses] == [
        (0.5, 0.0, 0.5),
        (1.0, 0.1, 0.5),
    ]
    actual = [
        marker for marker in _latest_markers(node)
        if marker.ns == "actual_vehicle_paths"
    ]
    assert len(actual) == 1
    assert actual[0].type == visualization.Marker.LINE_STRIP
    assert actual[0].color.a == pytest.approx(1.0)

    exported = display.actual_tracks()
    assert exported["cf1"] == (
        (0.5, 0.0, 0.5),
        (1.0, 0.1, 0.5),
    )
    exported["cf1"] += ((99.0, 99.0, 99.0),)
    exported.clear()
    assert len(display.actual_tracks()["cf1"]) == 2

    display.update_actual_paths({
        "cf1": [
            (2.0, 0.0, 0.5),
            (2.5, 0.0, 0.5),
            (3.0, 0.0, 0.5),
        ]
    })

    assert len(node.publishers[cf1_topic].messages[-1].poses) == 2
    # A retained transient-local publisher receives an empty Path to clear a
    # vehicle omitted from the replacement update.
    assert node.publishers[cf2_topic].messages[-1].poses == []
    actual = [
        marker for marker in _latest_markers(node)
        if marker.ns == "actual_vehicle_paths"
    ]
    assert len(actual) == 1
    assert [_xyz(point) for point in actual[0].points] == [
        (2.5, 0.0, 0.5),
        (3.0, 0.0, 0.5),
    ]


def test_sanitised_vehicle_topic_collisions_fail_before_publication(
    visualizer,
):
    node, display = visualizer

    with pytest.raises(ValueError, match="both map to ROS component"):
        display.publish_vehicle_paths({
            "cf/1": [(0.0, 0.0, 0.5)],
            "cf 1": [(0.0, 0.0, 0.5)],
        })

    assert set(node.publishers) == {
        "/bi_apf_rrt/mission_markers",
        "/bi_apf_rrt/centroid_path",
    }
