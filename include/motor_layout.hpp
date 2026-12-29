#pragma once
#include <algorithm>
#include <cmath>
#include "robot_ports.hpp"

namespace brain {
// Slots are ordered down each column. A group gets a heading and up to four
// rows. Oversized groups continue with the same heading in the next column.
struct Block {
  const char* title;
  int first, count, column, row, slots;
  bool drive;
};
struct MotorLayout {
  int ports[21]{};
  Block blocks[21]{};
  bool used[22]{};
  int size=0, blockCount=0, column=0, row=0;
  void clear() {
    size=blockCount=column=row=0;
    std::fill_n(used,22,false);
  }
  void add(int signedPort) {
    if (signedPort < -21 || signedPort > 21 || !signedPort) return;
    int p=robot_ports::physical(signedPort);
    if (used[p]) return;  // Direction and duplicate declarations do not create extra rows.
    used[p]=true;
    ports[size++]=p;
  }
  void finish(int start, const char* title, bool drive=false) {
    for (int at=start; at<size;) {
      int count=std::min(4,size-at);
      if (count==4 && size-at==5) count=3;
      int slots=title ? std::max(2,count) : 1;
      if (row+slots>4) { ++column; row=0; }
      blocks[blockCount++]={title,at,count,column,row,slots,drive};
      at+=count;
      row+=slots;
    }
  }
  void solo(int port) {
    int start=size;
    add(port);
    finish(start,nullptr);
  }
  int pages() const { return 1+column/2; }
};
}  // namespace brain
