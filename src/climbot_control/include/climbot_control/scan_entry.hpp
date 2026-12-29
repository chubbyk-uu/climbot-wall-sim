// Copyright 2026 jerry
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#ifndef CLIMBOT_CONTROL__SCAN_ENTRY_HPP_
#define CLIMBOT_CONTROL__SCAN_ENTRY_HPP_

#include "climbot_control/line_tracker.hpp"

namespace climbot_control
{

/// Where the robot sits relative to a line: how far along it, how far off it.
struct LineOffset
{
  double along{0.0};
  double cross{0.0};
};

/// Project a position onto a line, giving its along and signed cross offsets.
///
/// Returns zeros for a line with no length; the caller decides whether that is
/// a fault, because a zero-length nominal scan is one and a zero-length
/// reference the robot is standing on is not.
LineOffset offsetFromLine(const Point2 & start, const Point2 & end, const Point2 & robot);

/// What to do about the offset the robot ends a turn with.
enum class ScanEntry
{
  /// Small enough to accept: freeze a line parallel to the nominal one here.
  LOCK_PARALLEL,
  /// Too big to accept, small enough to drive out: one forward arc onto it.
  ARC_ENTRY,
  /// Beyond what the entry can recover. Nothing here can fix it.
  TOO_FAR,
};

/// Classify a post-turn cross offset. parallel <= maximum is the caller's
/// promise; the thresholds come from control.yaml and are validated there.
ScanEntry classifyScanOffset(double cross, double parallel, double maximum);

/// Worst normal offset entering the first scan line could leave, in metres.
///
/// The robot drives at the first waypoint, turns onto the scan heading, and
/// slides down the wall by an amount proportional to that turn. Some of that
/// slide is already paid for: the approach aims at a target lifted above the
/// waypoint, and the lift is the reservation. What is left over only shows up
/// as a scan offset to the extent the scan line runs across gravity - a scan
/// straight up or down the wall absorbs the slide along its own length, where
/// it is not an offset at all.
double firstScanEntryBudget(
  const Point2 & robot, const Point2 & first, const Point2 & second,
  const Point2 & lifted_target, const Point2 & gravity,
  double turn_slip_per_degree, double approach_tolerance);

/// Whether a measured turn drop disagrees with what the constant predicts.
///
/// The turn reservation trusts turn_slip_per_degree_m completely, so it is
/// only safe while that constant still describes this wall. Turns under ten
/// degrees are never judged: the drop is too small to tell from noise, and
/// reporting on them would train an operator to ignore the warning.
bool turnSlipLooksStale(
  double turn_radians, double observed_drop, double slip_per_degree);

}  // namespace climbot_control

#endif  // CLIMBOT_CONTROL__SCAN_ENTRY_HPP_
