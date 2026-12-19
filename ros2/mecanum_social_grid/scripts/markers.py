"""RViz diagnostics for the exact paths used in the grid. No controller commands."""

from geometry_msgs.msg import Point
from rclpy.duration import Duration
from visualization_msgs.msg import Marker, MarkerArray


def markers(header, state, radius):
    result = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])

    def point(xy, height):
        return Point(x=float(xy[0]), y=float(xy[1]), z=height)

    def create(key, ns, kind, width, color):
        # E09 track IDs are uint32. RViz accepts signed int32.
        marker_id = (int(key) + 2**31) % 2**32 - 2**31
        m = Marker(header=header, id=marker_id, ns=ns, type=kind)
        m.lifetime = Duration(seconds=0.25).to_msg()
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = width
        m.color.r, m.color.g, m.color.b, m.color.a = color
        result.markers.append(m)
        return m

    for row in state["tracks"]:
        key = row["id"]
        past = create(key, "history", Marker.LINE_STRIP, 0.025, (0.72, 0.78, 0.84, 1.0))
        past.points = [point(p, 0.06) for p in row["history"]]
        label = create(key, "id", Marker.TEXT_VIEW_FACING, 0.14, (1.0, 1.0, 1.0, 1.0))
        label.pose.position = point(row["xy"], 0.36)
        label.text = f"#{key} " + ("held" if row["held"] else state["model"])
        future = [row["xy"]] * 12 if row["held"] else row["nn"]
        if not row["held"]:
            line = create(
                key, "forecast", Marker.LINE_STRIP, 0.045, (0.1, 0.86, 1.0, 1.0)
            )
            line.points = [point(p, 0.12) for p in [row["xy"], *future]]
        for step, xy in [(0, row["xy"]), (6, future[5]), (12, future[11])]:
            if step and row["held"]:
                continue
            zone = create(
                key,
                f"mask_{step}",
                Marker.CYLINDER,
                2.0 * radius,
                (0.05, 0.84, 1.0, 0.55 - step * 0.03),
            )
            zone.pose.position = point(xy, 0.025 + step * 0.002)
            zone.scale.z = 0.01
    return result
