#!/usr/bin/env python3

"""Preserve each floor's physical z when showing costmaps in RViz."""

import rospy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Int32


class CostmapDisplayZ:
    def __init__(self):
        self._active_floor = 0
        active_floor_topic = rospy.get_param(
            "~active_floor_topic", "/competition_slam/current_floor"
        )
        self._active_floor_subscription = rospy.Subscriber(
            active_floor_topic, Int32, self._active_floor_callback, queue_size=1
        )
        configured_rectangles = rospy.get_param("~free_rectangles", [])
        self._free_rectangles = [
            tuple(float(value) for value in rectangle)
            for rectangle in configured_rectangles
            if isinstance(rectangle, (list, tuple)) and len(rectangle) == 4
        ]
        self._subscriptions = []
        for index, default_z in enumerate((0.0, 2.6, 5.2)):
            input_topic = rospy.get_param(
                "~input_%d" % index,
                "/global_costmap/costmap/costmap"
                if index == 0
                else "/global_costmap_floor_%d/costmap/costmap" % index,
            )
            output_topic = rospy.get_param(
                "~output_%d" % index,
                "/competition_slam/floor_%d/costmap_display" % index,
            )
            floor_z = float(rospy.get_param("~floor_z_%d" % index, default_z))
            publisher = rospy.Publisher(output_topic, OccupancyGrid, queue_size=1, latch=True)
            rectangles = self._free_rectangles if index == 0 else []
            self._subscriptions.append(
                rospy.Subscriber(
                    input_topic, OccupancyGrid, self._callback,
                    callback_args=(index, publisher, floor_z, rectangles), queue_size=1
                )
            )
            rospy.loginfo("代价地图 RViz 高度转发：%s -> %s，z=%.3f。", input_topic, output_topic, floor_z)

    def _active_floor_callback(self, message):
        if message is None or message.data < 0 or message.data > 2:
            return
        self._active_floor = int(message.data)
        rospy.loginfo("代价地图 RViz 显示楼层门控切换：允许 0~%d 层。", self._active_floor)

    def _callback(self, message, context):
        index, publisher, floor_z, rectangles = context
        # costmap_2d 节点会在收到静态地图前发布一张默认空图。尚未到达的
        # 楼层禁止转发这张空图，避免 RViz 提前显示三楼空地图；已经到过的
        # 楼层仍可继续更新和保持显示。
        if index > self._active_floor:
            return
        display = OccupancyGrid()
        display.header = message.header
        display.info = message.info
        display.info.origin.position.z = floor_z
        display.data = list(message.data)
        # 膨胀层会把强制通行区域边缘改成代价 99；这些矩形是场景
        # 明确指定的可通行区域，RViz 显示时恢复为真正的自由代价 0。
        for row in range(display.info.height):
            y = display.info.origin.position.y + (row + 0.5) * display.info.resolution
            for column in range(display.info.width):
                x = display.info.origin.position.x + (column + 0.5) * display.info.resolution
                if any(x0 <= x < x1 and y0 <= y < y1 for x0, x1, y0, y1 in rectangles):
                    display.data[row * display.info.width + column] = 0
        publisher.publish(display)


def main():
    rospy.init_node("costmap_display_z")
    CostmapDisplayZ()
    rospy.spin()


if __name__ == "__main__":
    main()
