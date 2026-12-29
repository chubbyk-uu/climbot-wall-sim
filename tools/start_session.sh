#!/bin/bash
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


# Bash background jobs inherit SIGINT ignored. ROS launch relies on Python
# receiving it to forward an orderly shutdown to its children. Reset before
# Python starts, while preserving the session leader PID for bookkeeping.
exec setsid env --default-signal=INT "$@"
