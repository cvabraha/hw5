/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>

namespace{
  constexpr int MIN_STINT = 1000;
  int countInRange(const std::vector<int> &v, int lo, int hi){
    return static_cast<int>(std::upper_bound(v.begin(), v.end(), hi) - std::lower_bound(v.begin(), v.end(), lo));
  }
}

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

bool Search::isDone(int r) const
{
  return mothership.getRobotPosition(r) >= limit[r];
}

int Search::signalAt(int r) const
{
  int p = mothership.getRobotPosition(r);
  int total = 0;
  int ids[3] = {(r + n - 1) % n, r, (r + 1) % n};
  for (int i = 0; i < 3; ++i)
  {
    bool dup = false; // handles tiny N where neighbors coincide
    for (int j = 0; j < i; ++j) dup = dup || ids[j] == ids[i];
    if (!dup)
      total += countInRange(debris[ids[i]], p - SIGNAL_RANGE, p + SIGNAL_RANGE);
  }
  return total;
}

void Search::pushEntry(int r)
{
  ++version[r];
  heap.push({signalAt(r), mothership.getRobotPosition(r), r, version[r]});
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  n = mothership.getRobotCount();
  limit.assign(n, TETHER_LENGTH);
  debris.assign(n, {});
  version.assign(n, 0);

  // One pass over abysses: keep the nearest per robot.
  for (const Location &a : mothership.getAbysses())
    limit[a.robot] = std::min(limit[a.robot], a.segment - 1);

  for (int r = 0; r < n; ++r)
    if (!isDone(r)) pushEntry(r);

  while (!heap.empty())
  {
    Entry e = heap.top();
    heap.pop();
    int r = e.robot;
    if (e.version != version[r] || isDone(r)) continue; // stale

    if (mothership.getActiveRobot() != r) mothership.switchToRobot(r);

    int start = mothership.getRobotPosition(r);
    bool foundDebris = false;

    while (mothership.getRobotPosition(r) < limit[r])
    {
      int pos = mothership.getRobotPosition(r);
      DriveResult res = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, limit[r] - pos));
      pos = mothership.getRobotPosition(r);

      if (res.reason == DriveStopReason::ShipwreckFound)
        return SearchResult{true, Location{r, pos}};

      if (res.reason == DriveStopReason::DebrisFound)
      {
        debris[r].push_back(pos);
        foundDebris = true;
      }

      // Leave only after a minimum stint AND once the signal has died out.
      if (pos - start >= MIN_STINT && signalAt(r) == 0) break;
    }

    // Re-score this robot, and its neighbors if new debris changed their signal.
    if (!isDone(r)) pushEntry(r);
    if (foundDebris)
    {
      int left = (r + n - 1) % n, right = (r + 1) % n;
      if (left != r && !isDone(left)) pushEntry(left);
      if (right != r && right != left && !isDone(right)) pushEntry(right);
    }
  }

  return SearchResult{false, Location{}}; // every robot exhausted
}
