# Copyright 2026 jerry
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

"""Offer an Action server whose Goal decision never returns."""

from threading import Event

from climbot_interfaces.action import ExecuteCoverage
import rclpy
from rclpy.action import ActionServer, GoalResponse


def main():
    """Run until the recovery test kills this deliberately wedged executor."""
    rclpy.init()
    node = rclpy.create_node('unanswering_executor')

    def never_decide(_goal):
        Event().wait()
        return GoalResponse.ACCEPT

    server = ActionServer(
        node, ExecuteCoverage, '/coverage/execute',
        goal_callback=never_decide,
        execute_callback=lambda _goal: ExecuteCoverage.Result())
    try:
        rclpy.spin(node)
    finally:
        server.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
