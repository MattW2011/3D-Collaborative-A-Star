#include <array>
#include <list>
#include <cstdint>
#include <tuple>
#include <vector>
#include <queue>
#include <unordered_map>
#include <limits>
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <fstream>
#include <string>
#include <cmath>

const int MAP_WIDTH =100;
const int MAP_HEIGHT =100;
const int MAP_DEPTH =100;
const int bytesPerSlice = (MAP_WIDTH * MAP_HEIGHT +7) /8;

std::array<std::array<uint8_t, bytesPerSlice>, MAP_DEPTH> baseMap;

const int NUM_AGENTS =4;

// agentPaths: vector of (x,y,z,t)
std::array<std::vector<std::tuple<int, int, int, int>>, NUM_AGENTS> agentPaths;

#pragma region -------------------- Map accessors (bit-packed) --------------------
static inline bool inBoundsXY(int x, int y, int z) {
 return x >=0 && x < MAP_WIDTH && y >=0 && y < MAP_HEIGHT && z >=0 && z < MAP_DEPTH;
}

static inline size_t flatten2D(int x, int y) {
 return static_cast<size_t>(y) * static_cast<size_t>(MAP_WIDTH) + static_cast<size_t>(x);
}

static inline bool getCell(int x, int y, int z) {
 if (!inBoundsXY(x, y, z)) return true; // treat out-of-bounds as occupied
 size_t idx = flatten2D(x, y);
 size_t byteIndex = idx >>3;
 uint8_t bitMask = static_cast<uint8_t>(1u << (idx &7));
 return (baseMap[static_cast<size_t>(z)][byteIndex] & bitMask) !=0;
}

static inline void setCell(int x, int y, int z, bool occupied) {
 if (!inBoundsXY(x, y, z)) return;
 size_t idx = flatten2D(x, y);
 size_t byteIndex = idx >>3;
 uint8_t bitMask = static_cast<uint8_t>(1u << (idx &7));
 uint8_t& byteRef = baseMap[static_cast<size_t>(z)][byteIndex];
 if (occupied) byteRef |= bitMask;
 else byteRef &= static_cast<uint8_t>(~bitMask);
}

static inline void clearMap() {
 for (size_t z =0; z < static_cast<size_t>(MAP_DEPTH); ++z) {
 for (size_t i =0; i < bytesPerSlice; ++i) {
 baseMap[z][i] =0;
 }
 }
}

static inline void fillMap() {
 for (size_t z =0; z < static_cast<size_t>(MAP_DEPTH); ++z) {
 for (size_t i =0; i < bytesPerSlice; ++i) {
 baseMap[z][i] =0xFF;
 }
 }
}

static inline void rectObstacle(int x0, int y0, int z0, int x1, int y1, int z1) {
 for (int z = z0; z <= z1; ++z) {
 for (int y = y0; y <= y1; ++y) {
 for (int x = x0; x <= x1; ++x) {
 setCell(x, y, z, true);
 }
 }
 }
}

static inline void sphereObstacle(int centerX, int centerY, int centerZ, int radius) {
 int r2 = radius * radius;
 for (int z = centerZ - radius; z <= centerZ + radius; ++z) {
 for (int y = centerY - radius; y <= centerY + radius; ++y) {
 for (int x = centerX - radius; x <= centerX + radius; ++x) {
 int dx = x - centerX;
 int dy = y - centerY;
 int dz = z - centerZ;
 if (dx * dx + dy * dy + dz * dz <= r2) {
 setCell(x, y, z, true);
 }
 }
 }
 }
}

static inline void cubeObstacle(int centerX, int centerY, int centerZ, int halfSize) {
 rectObstacle(centerX - halfSize, centerY - halfSize, centerZ - halfSize,
 centerX + halfSize, centerY + halfSize, centerZ + halfSize);
}

static inline void rectClear(int x0, int y0, int z0, int x1, int y1, int z1) {
 for (int z = z0; z <= z1; ++z) {
 for (int y = y0; y <= y1; ++y) {
 for (int x = x0; x <= x1; ++x) {
 setCell(x, y, z, false);
 }
 }
 }
}

static inline void sphereClear(int centerX, int centerY, int centerZ, int radius) {
 int r2 = radius * radius;
 for (int z = centerZ - radius; z <= centerZ + radius; ++z) {
 for (int y = centerY - radius; y <= centerY + radius; ++y) {
 for (int x = centerX - radius; x <= centerX + radius; ++x) {
 int dx = x - centerX;
 int dy = y - centerY;
 int dz = z - centerZ;
 if (dx * dx + dy * dy + dz * dz <= r2) {
 setCell(x, y, z, false);
 }
 }
 }
 }
}

static inline void cubeClear(int centerX, int centerY, int centerZ, int halfSize) {
 rectClear(centerX - halfSize, centerY - halfSize, centerZ - halfSize,
 centerX + halfSize, centerY + halfSize, centerZ + halfSize);
}

#pragma endregion

#pragma region -------------------- Reservation helpers --------------------
static bool getAgentPositionAtTime(int agentIdx, int t, int& outX, int& outY, int& outZ) {
 // If exact time not found, assume the agent holds its last position forever.
 const auto& path = agentPaths[agentIdx];
 if (path.empty()) return false;

 int lastT = -1, lx =0, ly =0, lz =0;
 for (const auto& step : path) {
 int sx = std::get<0>(step);
 int sy = std::get<1>(step);
 int sz = std::get<2>(step);
 int st = std::get<3>(step);
 if (st == t) {
 outX = sx; outY = sy; outZ = sz;
 return true;
 }
 if (st > lastT) { lastT = st; lx = sx; ly = sy; lz = sz; }
 if (st > t) break;
 }
 // Hold at last position after the last timestamp.
 outX = lx; outY = ly; outZ = lz;
 return true;
}

static bool isVertexReserved(int x, int y, int z, int t, int ignoreAgentIdx) {
 for (int a =0; a < NUM_AGENTS; ++a) {
 if (a == ignoreAgentIdx) continue;
 int ax, ay, az;
 if (!agentPaths[a].empty() && getAgentPositionAtTime(a, t, ax, ay, az)) {
 if (ax == x && ay == y && az == z) return true;
 }
 }
 return false;
}

static bool isEdgeSwapReserved(int x0, int y0, int z0, int x1, int y1, int z1, int t, int ignoreAgentIdx) {
 // We move from (x0,y0,z0) at time t to (x1,y1,z1) at time t+1.
 for (int a =0; a < NUM_AGENTS; ++a) {
 if (a == ignoreAgentIdx) continue;
 int a_t_x, a_t_y, a_t_z;
 int a_t1_x, a_t1_y, a_t1_z;
 if (!agentPaths[a].empty() &&
 getAgentPositionAtTime(a, t, a_t_x, a_t_y, a_t_z) &&
 getAgentPositionAtTime(a, t +1, a_t1_x, a_t1_y, a_t1_z)) {
 // Edge swap conflict
 if (a_t_x == x1 && a_t_y == y1 && a_t_z == z1 &&
 a_t1_x == x0 && a_t1_y == y0 && a_t1_z == z0) {
 return true;
 }
 }
 }
 return false;
}
#pragma endregion

#pragma region -------------------- A* --------------------

int heuristicMultiplication =1;

// Penalties (kept zero)
static const int TurnPenalty =0;
static const int WaitPenalty =0;

struct Key {
 int x, y, z, t;
 bool operator==(const Key& o) const {
 return x == o.x && y == o.y && z == o.z && t == o.t;
 }
};

struct KeyHash {
 size_t operator()(const Key& k) const noexcept {
 // faster integer mix
 uint32_t x = static_cast<uint32_t>(k.x);
 uint32_t y = static_cast<uint32_t>(k.y);
 uint32_t z = static_cast<uint32_t>(k.z);
 uint32_t tt = static_cast<uint32_t>(k.t);
 return static_cast<size_t>((x *73856093u) ^ (y *19349663u) ^ (z *83492791u) ^ (tt *2667431u));
 }
};

// Move struct and precomputed neighbors
struct Move { int dx, dy, dz, cost; };
static const std::vector<Move> neighborMoves = []() {
 std::vector<Move> v;
 v.reserve(27);
 for (int dx = -1; dx <=1; ++dx) {
 for (int dy = -1; dy <=1; ++dy) {
 for (int dz = -1; dz <=1; ++dz) {
 int axes = (dx !=0) + (dy !=0) + (dz !=0);
 int cost =10;
 if (axes ==2) cost =14;
 else if (axes ==3) cost =17;
 // include wait as well (axes ==0)
 v.push_back(Move{ dx, dy, dz, cost + (axes ==0 ? WaitPenalty :0) });
 }
 }
 }
 return v;
}();

// Diagonal-aware3D heuristic using integer move costs (10,14,17)
static inline int diagonal3DHeuristic(int x1, int y1, int z1, int x2, int y2, int z2) {
 int dx = std::abs(x1 - x2);
 int dy = std::abs(y1 - y2);
 int dz = std::abs(z1 - z2);
 // manual min/max to avoid initializer_list overhead
 int a = dx;
 if (dy < a) a = dy;
 if (dz < a) a = dz;
 int c = dx;
 if (dy > c) c = dy;
 if (dz > c) c = dz;
 int b = dx + dy + dz - a - c;
 // costs:3-axis diagonal =17,2-axis diagonal =14, straight =10
 return 17 * a +14 * (b - a) +10 * (c - b);
}

struct Node {
 Key k;
 int g;
 int f;
};

struct NodeGreater {
 bool operator()(const Node& a, const Node& b) const {
 // Tie-breaker: if f equal, prefer larger g (deeper exploration)
 if (a.f == b.f) return a.g < b.g;
 return a.f > b.f;
 }
};

// Optional cap to avoid infinite search when waiting is allowed.
static inline int timeHorizonCap(int sx, int sy, int sz, int ex, int ey, int ez) {
 // Use diagonal distance + smaller slack to speed up search
 int d = diagonal3DHeuristic(sx, sy, sz, ex, ey, ez) /10; // unscaled steps estimate
 return d + (MAP_WIDTH + MAP_HEIGHT + MAP_DEPTH) /6 +20;
}

static std::vector<std::tuple<int, int, int>> reconstructPath(
 const std::unordered_map<Key, Key, KeyHash>& cameFrom, Key goalKey)
{
 std::vector<std::tuple<int, int, int>> rev;
 Key cur = goalKey;
 for (;;) {
 rev.emplace_back(cur.x, cur.y, cur.z);
 auto it = cameFrom.find(cur);
 if (it == cameFrom.end()) break;
 cur = it->second;
 }
 std::reverse(rev.begin(), rev.end());
 return rev;
}

static void storeTimedPathForAgent(int agentIndex, const std::vector<std::tuple<int, int, int>>& path, int startTime =0) {
 auto& out = agentPaths[agentIndex];
 out.clear();
 out.reserve(path.size());
 int t = startTime;
 for (const auto& p : path) {
 out.emplace_back(std::get<0>(p), std::get<1>(p), std::get<2>(p), t++);
 }
}

std::vector<std::tuple<int, int, int>> findPath(int agentIndex, int startX, int startY, int startZ, int endX, int endY, int endZ) {
 std::vector<std::tuple<int, int, int>> empty;

 if (!inBoundsXY(startX, startY, startZ) || !inBoundsXY(endX, endY, endZ)) return empty;
 if (getCell(startX, startY, startZ) || getCell(endX, endY, endZ)) return empty;

 // If starting position is already reserved at time0 by another agent, fail fast.
 if (isVertexReserved(startX, startY, startZ,0, agentIndex)) return empty;

 const int horizon = timeHorizonCap(startX, startY, startZ, endX, endY, endZ);

 std::priority_queue<Node, std::vector<Node>, NodeGreater> open;
 std::unordered_map<Key, int, KeyHash> bestG;
 std::unordered_map<Key, Key, KeyHash> cameFrom;

 bestG.reserve(static_cast<size_t>(std::max(32, horizon *8)));
 cameFrom.reserve(static_cast<size_t>(std::max(32, horizon *8)));

 Key startKey{ startX, startY, startZ,0 };
 int startH = heuristicMultiplication * diagonal3DHeuristic(startX, startY, startZ, endX, endY, endZ);
 Node start{ startKey,0, startH };
 open.push(start);
 bestG[startKey] =0;

 while (!open.empty()) {
 Node cur = open.top();
 open.pop();

 // If we popped a worse g than recorded, skip.
 auto itBest = bestG.find(cur.k);
 if (itBest != bestG.end() && cur.g > itBest->second) continue;

 // Goal reached (position matches; time can be anything)
 if (cur.k.x == endX && cur.k.y == endY && cur.k.z == endZ) {
 auto path = reconstructPath(cameFrom, cur.k);
 // Store timed reservation for this agent starting at t =0
 storeTimedPathForAgent(agentIndex, path,0);
 return path;
 }

 if (cur.k.t >= horizon) continue; // avoid unbounded waiting

 for (const auto& m : neighborMoves) {
 int nx = cur.k.x + m.dx;
 int ny = cur.k.y + m.dy;
 int nz = cur.k.z + m.dz;
 int nt = cur.k.t +1;

 if (!inBoundsXY(nx, ny, nz)) continue;
 if (getCell(nx, ny, nz)) continue; // static obstacle

 // Dynamic reservations
 if (isVertexReserved(nx, ny, nz, nt, agentIndex)) continue;
 if (isEdgeSwapReserved(cur.k.x, cur.k.y, cur.k.z, nx, ny, nz, cur.k.t, agentIndex)) continue;

 Key nk{ nx, ny, nz, nt };

 int ng = cur.g + m.cost;

 auto it = bestG.find(nk);
 if (it != bestG.end() && ng >= it->second) continue;

 bestG[nk] = ng;
 cameFrom[nk] = cur.k;

 int h = heuristicMultiplication * diagonal3DHeuristic(nx, ny, nz, endX, endY, endZ);

 // Tie-breaker: prefer moves that reduce heuristic (small bonus)
 int heuristicDrop = diagonal3DHeuristic(cur.k.x, cur.k.y, cur.k.z, endX, endY, endZ) -
 diagonal3DHeuristic(nx, ny, nz, endX, endY, endZ);
 int tieBreaker = -std::min(heuristicDrop,1);

 open.push(Node{ nk, ng, ng + h + tieBreaker });
 }
 }

 // No path found
 return empty;
}
#pragma endregion

void writeTuplesToFile(const std::vector<std::tuple<int, int, int, int>>& data, const std::string& filename) {
 std::ofstream file(filename);
 if (!file.is_open()) {
 throw std::runtime_error("Could not open file.");
 }

 for (const auto& entry : data) {
 file << std::get<3>(entry) << " " << std::get<0>(entry) << " " << std::get<1>(entry) << " " << std::get<2>(entry) << "\n";
 }
}

int main() {
 // Initialize baseMap, set obstacles, define agent start/end positions, etc.
 clearMap();
 rectObstacle(0,0,45,100,100,55);
 rectClear(45,45,0,55,55,100);
 // Call findPath for each agent as needed.
 findPath(0,0,0,0,99,99,99);
 findPath(1,99,0,0,0,99,99);
 findPath(2,0,99,0,99,0,99);
 findPath(3,99,99,0,0,0,99);

 // Output or utilize the paths stored in agentPaths as needed.
 for (int i =0; i < NUM_AGENTS; ++i) {
 writeTuplesToFile(agentPaths[i], "agent_" + std::to_string(i) + "_path.txt");
 std::cout << "Agent " << i << " path:\n";
 for (const auto& step : agentPaths[i]) {
 std::cout << "(" << std::get<0>(step) << ", " << std::get<1>(step) << ", " << std::get<2>(step) << ", " << std::get<3>(step) << ")\n";
 }
 }
 return 0;
}
