/* Copyright 2026 jerry
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */
import QtQuick 2.12
import QtQuick.Layouts 1.3

Rectangle {
  width: 132
  height: 32
  Layout.minimumWidth: 132
  Layout.minimumHeight: 32
  color: "#dc24313c"
  radius: 5
  Text {
    anchors.centerIn: parent
    text: "RTF " + ClimbotWorldStats.factor
    color: "white"
    font.pixelSize: 14
  }
}
