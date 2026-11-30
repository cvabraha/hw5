/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include <queue>
#include <vector>

#include "mothership.h"

// #include "examples/robot_selector.h" // EXAMPLE

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED
  SearchResult findShipwreck(); // REQUIRED

private:
  struct Entry{
    int signal;
    int pos;
    int robot;
    int version;
    // max-heap: higher signal first, then shallower position, then lower id
    bool operator<(const Entry &o) const
    {
      if (signal != o.signal) return signal < o.signal;
      if (pos != o.pos) return pos > o.pos;
      return robot > o.robot;
    }
  };

  Mothership &mothership; // REQUIRED
  int n = 0;
  std::vector<int>limit;
  std::vector<std::vector<int>> debris;   
  std::vector<int> version;              
  std::priority_queue<Entry> heap;

  int signalAt(int robot) const;
  void pushEntry(int robot);
  bool isDone(int robot) const;
};
