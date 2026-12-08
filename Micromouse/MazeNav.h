#pragma once

#include <stdint.h>
#include <string.h>

class MazeNav {
 public:
  static constexpr uint8_t MAX_N = 16;
  static constexpr uint16_t INF = 0xffff;
  static constexpr uint8_t N = 0, E = 1, S = 2, W = 3;

  struct Cell {
    uint8_t known = 0;
    uint8_t walls = 0;
    bool visited = false;
    uint16_t flood = INF;
  };

  struct Decision {
    bool valid = false;
    bool atGoal = false;
    uint8_t direction = N;
    uint8_t nextX = 0;
    uint8_t nextY = 0;
    char relative = '?';
    bool knownOpen = false;
    uint16_t costNow = INF;
    uint16_t costNext = INF;
  };

  MazeNav() { reset(16); }

  bool reset(uint8_t size) {
    if (size < 2 || size > MAX_N) return false;
    size_ = size;
    memset(cells_, 0, sizeof(cells_));
    for (uint8_t y = 0; y < size_; ++y) {
      for (uint8_t x = 0; x < size_; ++x) {
        cells_[y][x].flood = INF;
        if (y == size_-1) putWall(x, y, N, true);
        if (x == size_-1) putWall(x, y, E, true);
        if (y == 0)       putWall(x, y, S, true);
        if (x == 0)       putWall(x, y, W, true);
      }
    }
    x_ = 0; y_ = 0; heading_ = N;
    centerGoal_ = size_ != 5;
    blockGoal_ = size_ == 5;
    blockX_ = blockY_ = static_cast<uint8_t>(size_ - 2);
    singleGoalX_ = singleGoalY_ = 0;
    refreshFlood();
    return true;
  }

  void mirrorHorizontal() {
    for (uint8_t y = 0; y < size_; ++y) {
      for (uint8_t x = 0; x < (size_ + 1) / 2; ++x) {
        const uint8_t otherX = static_cast<uint8_t>(size_ - 1 - x);
        const Cell first = cells_[y][x];
        const Cell second = cells_[y][otherX];
        cells_[y][x] = mirroredCell(second);
        cells_[y][otherX] = mirroredCell(first);
      }
    }
    x_ = static_cast<uint8_t>(size_ - 1 - x_);
    if (heading_ == E) heading_ = W;
    else if (heading_ == W) heading_ = E;
    if (blockGoal_) blockX_ = static_cast<uint8_t>(size_ - 2 - blockX_);
    else if (!centerGoal_) singleGoalX_ = static_cast<uint8_t>(size_ - 1 - singleGoalX_);
    refreshFlood();
  }

  uint8_t size() const { return size_; }
  uint8_t x() const { return x_; }
  uint8_t y() const { return y_; }
  uint8_t heading() const { return heading_; }
  bool centerGoal() const { return centerGoal_; }
  bool blockGoal() const { return blockGoal_; }
  uint8_t goalX() const { return blockGoal_ ? blockX_ : singleGoalX_; }
  uint8_t goalY() const { return blockGoal_ ? blockY_ : singleGoalY_; }
  const Cell& cell(uint8_t x, uint8_t y) const { return cells_[y][x]; }

  static char headingChar(uint8_t d) {
    static const char names[4] = {'N','E','S','W'};
    return names[d & 3];
  }
  static char arrow(uint8_t d) {
    static const char symbols[4] = {'^','>','v','<'};
    return symbols[d & 3];
  }
  static int parseHeading(char name) {
    switch (name) {
      case 'N': case 'n': return N;
      case 'E': case 'e': return E;
      case 'S': case 's': return S;
      case 'W': case 'w': case 'O': case 'o': return W;
      default: return -1;
    }
  }
  bool inBounds(int x, int y) const {
    return x >= 0 && y >= 0 && x < size_ && y < size_;
  }
  bool setPose(int x, int y, int heading) {
    if (!inBounds(x, y) || heading < 0 || heading > 3) return false;
    x_ = static_cast<uint8_t>(x);
    y_ = static_cast<uint8_t>(y);
    heading_ = static_cast<uint8_t>(heading);
    return true;
  }
  bool setGoal(int x, int y) {
    if (!inBounds(x, y)) return false;
    centerGoal_ = false;
    blockGoal_ = false;
    singleGoalX_ = static_cast<uint8_t>(x);
    singleGoalY_ = static_cast<uint8_t>(y);
    refreshFlood();
    return true;
  }
  void useCenterGoal() { centerGoal_ = true; blockGoal_ = false; refreshFlood(); }
  bool useGoalBlock2(int x, int y) {
    if (!inBounds(x,y) || !inBounds(x+1,y+1)) return false;
    centerGoal_ = false; blockGoal_ = true;
    blockX_ = static_cast<uint8_t>(x); blockY_ = static_cast<uint8_t>(y);
    refreshFlood();
    return true;
  }
  bool isGoal(uint8_t x, uint8_t y) const {
    if (blockGoal_) return x >= blockX_ && x <= blockX_ + 1 && y >= blockY_ && y <= blockY_ + 1;
    if (!centerGoal_) return x == singleGoalX_ && y == singleGoalY_;
    const uint8_t low = static_cast<uint8_t>((size_ - 1) / 2);
    const uint8_t high = static_cast<uint8_t>(size_ / 2);
    return x >= low && x <= high && y >= low && y <= high;
  }

  bool observe(uint8_t left, uint8_t front, uint8_t right, uint8_t &conflicts) {
    conflicts = 0;
    if (left > 1 || front > 1 || right > 1) return false;
    const uint8_t dirs[3] = {
      static_cast<uint8_t>((heading_ + 3) & 3),
      heading_,
      static_cast<uint8_t>((heading_ + 1) & 3)
    };
    const uint8_t vals[3] = {left, front, right};
    for (int i=0; i<3; ++i) {
      int nx,ny;
      neighbor(x_,y_,dirs[i],nx,ny);
      if (!inBounds(nx,ny) && vals[i] == 0) return false;
    }
    for (int i=0; i<3; ++i) {
      const uint8_t bit = static_cast<uint8_t>(1U << dirs[i]);
      Cell &c = cells_[y_][x_];
      if ((c.known & bit) && ((c.walls & bit) != 0) != (vals[i] != 0)) ++conflicts;
      putWall(x_,y_,dirs[i],vals[i] != 0);
    }
    cells_[y_][x_].visited = true;
    refreshFlood();
    return true;
  }


  void refreshFlood() {
    uint8_t qx[MAX_N*MAX_N];
    uint8_t qy[MAX_N*MAX_N];
    uint16_t head = 0, tail = 0;
    for (uint8_t y=0;y<size_;++y) {
      for (uint8_t x=0;x<size_;++x) {
        Cell &c=cells_[y][x];
        c.flood=INF;
        if (isGoal(x,y)) {
          c.flood=0;
          qx[tail]=x; qy[tail]=y; ++tail;
        }
      }
    }
    while (head<tail) {
      uint8_t x=qx[head],y=qy[head]; ++head;
      uint16_t nextCost=static_cast<uint16_t>(cells_[y][x].flood+1);
      for (uint8_t dir=0;dir<4;++dir) {
        const uint8_t bit=static_cast<uint8_t>(1U<<dir);
        if ((cells_[y][x].known & bit) && (cells_[y][x].walls & bit)) continue;
        int nx,ny; neighbor(x,y,dir,nx,ny);
        if (!inBounds(nx,ny)) continue;
        Cell &other=cells_[ny][nx];
        if (other.flood != INF) continue;
        other.flood=nextCost;
        qx[tail]=static_cast<uint8_t>(nx);
        qy[tail]=static_cast<uint8_t>(ny);
        ++tail;
      }
    }
  }

  Decision next() const {
    Decision best;
    best.costNow = cells_[y_][x_].flood;
    best.atGoal = isGoal(x_,y_);
    if (best.atGoal || best.costNow == INF) return best;

    const uint8_t relative[4] = {0,3,1,2};
    const char action[4] = {'F','L','R','B'};
    bool preferredUnvisited=false;
    for (uint8_t i=0;i<4;++i) {
      uint8_t d=static_cast<uint8_t>((heading_+relative[i])&3);
      uint8_t bit=static_cast<uint8_t>(1U<<d);
      const Cell &current=cells_[y_][x_];
      if ((current.known&bit)&&(current.walls&bit)) continue;
      int nx,ny; neighbor(x_,y_,d,nx,ny);
      if (!inBounds(nx,ny)) continue;
      const Cell &candidate=cells_[ny][nx];
      if (candidate.flood>=best.costNow) continue;
      bool unvisited=!candidate.visited;
      if (!best.valid || candidate.flood<best.costNext ||
         (candidate.flood==best.costNext && unvisited && !preferredUnvisited)) {
        best.valid=true;
        best.direction=d;
        best.nextX=static_cast<uint8_t>(nx);
        best.nextY=static_cast<uint8_t>(ny);
        best.relative=action[i];
        best.knownOpen=(current.known&bit) && !(current.walls&bit);
        best.costNext=candidate.flood;
        preferredUnvisited=unvisited;
      }
    }
    return best;
  }

  bool confirmTurnDirection(uint8_t direction) {
    if(direction > W) return false;
    heading_ = direction;
    return true;
  }

  bool noteFrontWall(bool wall, bool &conflict) {
    conflict = false;
    int nx, ny;
    neighbor(x_,y_,heading_,nx,ny);
    if(!inBounds(nx,ny) && !wall) return false;
    const uint8_t bit = static_cast<uint8_t>(1U << heading_);
    const Cell &c = cells_[y_][x_];
    conflict = (c.known & bit) && (((c.walls & bit) != 0) != wall);
    putWall(x_,y_,heading_,wall);
    refreshFlood();
    return true;
  }

  bool commitConfirmedStep(const Decision &expected) {
    if (!expected.valid || isGoal(x_,y_)) return false;
    int nx,ny;
    neighbor(x_,y_,expected.direction,nx,ny);
    if (!inBounds(nx,ny) || (uint8_t)nx != expected.nextX ||
        (uint8_t)ny != expected.nextY || heading_ != expected.direction) return false;
    const uint8_t bit = static_cast<uint8_t>(1U << expected.direction);
    const Cell &c = cells_[y_][x_];
    if (!(c.known & bit) || (c.walls & bit)) return false;
    cells_[y_][x_].visited = true;
    x_ = expected.nextX; y_ = expected.nextY;
    return true;
  }

  bool commitConfirmedReverseStep(const Decision &expected) {
    if (!expected.valid || expected.relative != 'B' || isGoal(x_,y_)) return false;
    if (expected.direction != ((heading_ + 2) & 3)) return false;
    int nx,ny;
    neighbor(x_,y_,expected.direction,nx,ny);
    if (!inBounds(nx,ny) || (uint8_t)nx != expected.nextX ||
        (uint8_t)ny != expected.nextY) return false;
    const uint8_t bit=static_cast<uint8_t>(1U << expected.direction);
    const Cell &c=cells_[y_][x_];
    if (!(c.known & bit) || (c.walls & bit) || !cells_[ny][nx].visited) return false;
    cells_[y_][x_].visited=true;
    x_=expected.nextX; y_=expected.nextY;
    return true;
  }


  bool simulateStep(Decision &applied) {
    applied=next();
    if (!applied.valid) return false;
    cells_[y_][x_].visited=true;
    x_=applied.nextX; y_=applied.nextY;
    heading_=applied.direction;
    return true;
  }

 private:
  Cell cells_[MAX_N][MAX_N];
  uint8_t size_=16, x_=0, y_=0, heading_=N;
  bool centerGoal_=true;
  bool blockGoal_=false;
  uint8_t blockX_=0, blockY_=0;
  uint8_t singleGoalX_=0, singleGoalY_=0;

  static uint8_t mirrorEW(uint8_t mask) {
    const uint8_t ew = static_cast<uint8_t>((1U << E) | (1U << W));
    uint8_t swapped = static_cast<uint8_t>(mask & static_cast<uint8_t>(~ew));
    if (mask & (1U << E)) swapped |= (1U << W);
    if (mask & (1U << W)) swapped |= (1U << E);
    return swapped;
  }
  static Cell mirroredCell(Cell c) {
    c.known = mirrorEW(c.known);
    c.walls = mirrorEW(c.walls);
    return c;
  }
  static uint8_t opposite(uint8_t d) { return static_cast<uint8_t>((d+2)&3); }
  static void neighbor(int x,int y,uint8_t dir,int &nx,int &ny) {
    static const int8_t dx[4]={0,1,0,-1};
    static const int8_t dy[4]={1,0,-1,0};
    nx=x+dx[dir]; ny=y+dy[dir];
  }
  void putWall(uint8_t x,uint8_t y,uint8_t dir,bool wall) {
    const uint8_t bit=static_cast<uint8_t>(1U<<dir);
    Cell &here=cells_[y][x];
    here.known|=bit;
    if (wall) here.walls|=bit; else here.walls&=static_cast<uint8_t>(~bit);
    int nx,ny; neighbor(x,y,dir,nx,ny);
    if (!inBounds(nx,ny)) return;
    const uint8_t oppositeBit=static_cast<uint8_t>(1U<<opposite(dir));
    Cell &there=cells_[ny][nx];
    there.known|=oppositeBit;
    if (wall) there.walls|=oppositeBit;
    else there.walls&=static_cast<uint8_t>(~oppositeBit);
  }
};
