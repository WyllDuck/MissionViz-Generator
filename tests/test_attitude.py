"""EphemerisSample attitude: orientation + angular_velocity + covariance.

EphemerisSample mirrors RelativeState's attitude fields. orientation is the
body frame relative to the ephemeris `frame` (ECEF/ICRF/TEME), [w,x,y,z] at
the module API; identity when the generator supplies no attitude.
"""

import math

import numpy as np
import pytest

from missionviz.model import (Recording, MissionObject, DataTopic,
                              EphemerisPosition, enu_to_ecef_quaternion,
                              quaternion_multiply)
from missionviz.orchestrator import MissionVizOrchestrator
from missionviz_msgs.types import get_typestore


def make_rec(with_attitude=True):
    rec = Recording(name="att", epoch="2025-01-01T00:00:00Z", duration_s=10.0)
    series = {
        "t": [0.0, 5.0],
        "position": np.array([[6.4e6, 0.0, 0.0], [6.4e6, 0.0, 100.0]]),
        "velocity": np.zeros((2, 3)),
        "acceleration": np.zeros((2, 3)),
        "frame_id": ["ecef", "ecef"],
        "center_body": "EARTH",
        "object_id": "v",
    }
    if with_attitude:
        series["orientation"] = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [math.cos(math.pi / 8), 0.0, 0.0, math.sin(math.pi / 8)],
        ])
        series["angular_velocity"] = np.array([[0.0, 0.0, 0.1], [0.0, 0.0, 0.2]])
        series["covariance"] = np.zeros((2, 36))
    rec.add_topic(DataTopic("/ephemeris/v", "ephemeris", series))
    o = MissionObject("v")
    o.add_snapshot(0.0, position=EphemerisPosition(
        (6.4e6, 0.0, 0.0),
        orientation=(math.cos(math.pi / 8), 0.0, 0.0, math.sin(math.pi / 8))))
    o.add_snapshot(10.0, position=EphemerisPosition((6.4e6, 0.0, 100.0)))
    rec.add_object(o)
    return rec


def read_messages(path, topic):
    from rosbags.rosbag1 import Reader
    ts = get_typestore()
    out = []
    with Reader(path) as r:
        for conn, _stamp, raw in r.messages():
            if conn.topic == topic:
                out.append(ts.deserialize_ros1(raw, conn.msgtype))
    return out


def test_attitude_roundtrip_through_the_bag(tmp_path):
    out = tmp_path / "att.bag"
    MissionVizOrchestrator().generate(make_rec(), out)

    msgs = read_messages(out, "/ephemeris/v")
    assert len(msgs) == 2
    q0, q1 = msgs[0].orientation, msgs[1].orientation
    # [w,x,y,z] module rows -> ROS (x,y,z,w) fields
    assert (q0.x, q0.y, q0.z, q0.w) == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert (q1.x, q1.y, q1.z, q1.w) == pytest.approx(
        (0.0, 0.0, math.sin(math.pi / 8), math.cos(math.pi / 8)))
    assert list(msgs[1].angular_velocity) == pytest.approx([0.0, 0.0, 0.2])
    assert len(msgs[1].covariance) == 36

    # Object snapshots carry no position anymore: the object's attitude lives
    # in its generated position topic (/mviz/position/v).
    snaps = read_messages(out, "/mviz/objects")
    assert all(not hasattr(s, "ephemeris") for s in snaps)
    pos_msgs = read_messages(out, "/mviz/position/v")
    assert len(pos_msgs) == 2
    qs = [m.orientation for m in pos_msgs]
    assert (qs[0].z, qs[0].w) == pytest.approx((math.sin(math.pi / 8), math.cos(math.pi / 8)))
    # second position sample supplied no attitude -> identity default
    assert (qs[1].x, qs[1].y, qs[1].z, qs[1].w) == pytest.approx((0.0, 0.0, 0.0, 1.0))


def test_missing_attitude_defaults_to_identity_not_zero(tmp_path):
    out = tmp_path / "noatt.bag"
    MissionVizOrchestrator().generate(make_rec(with_attitude=False), out)
    for m in read_messages(out, "/ephemeris/v"):
        q = m.orientation
        assert (q.x, q.y, q.z, q.w) == pytest.approx((0.0, 0.0, 0.0, 1.0))
        assert list(m.angular_velocity) == pytest.approx([0.0, 0.0, 0.0])


def test_enu_helper_matches_cesium_reference():
    # Numerically verified against Cesium.Transforms.headingPitchRollQuaternion
    # (HPR 0,0,0) at these geodetic positions.
    reference = {
        (0.0, -52.78): (0.6701340956474542, 0.6701340956474543,
                        0.22565525442756418, 0.22565525442756423),
        (45.0, 7.0): (0.6121811003781618, 0.25357371440511983,
                      0.2866129459210052, 0.6919448611941972),
        (89.9, 0.0): (0.7071065119402606, 0.000617066996423629,
                      0.000617066996423629, 0.7071065119402606),
    }
    for (lat, lon), q_ref in reference.items():
        q = enu_to_ecef_quaternion(lat, lon)
        # quaternion double cover: compare up to sign
        assert abs(sum(a * b for a, b in zip(q, q_ref))) == pytest.approx(1.0, abs=1e-9)


def test_quaternion_multiply_composition():
    # 90 deg about z, then 90 deg about x: z-axis -> x-axis -> -y? Verify with
    # a concrete vector rotation instead of memorized products.
    def rotate(q, v):
        # v' = q * (0,v) * q_conj
        qc = (q[0], -q[1], -q[2], -q[3])
        p = quaternion_multiply(quaternion_multiply(q, (0.0, *v)), qc)
        return p[1:]

    qz90 = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
    x, y, z = rotate(qz90, (1.0, 0.0, 0.0))
    assert (x, y, z) == pytest.approx((0.0, 1.0, 0.0), abs=1e-12)
    # composition order: a ⊗ b applies b first, then a (Cesium convention)
    qx90 = (math.cos(math.pi / 4), math.sin(math.pi / 4), 0.0, 0.0)
    q = quaternion_multiply(qx90, qz90)
    x, y, z = rotate(q, (1.0, 0.0, 0.0))
    assert (x, y, z) == pytest.approx((0.0, 0.0, 1.0), abs=1e-12)
