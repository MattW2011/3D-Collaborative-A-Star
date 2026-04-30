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
#include <ctime>
#include <chrono>
#include <thread>
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <psapi.h>
#include <direct.h>

// 3D multi agent
int MAP_WIDTH;
int MAP_HEIGHT;
int MAP_DEPTH;
int mapBytes;
int NUM_AGENTS;

std::vector<uint8_t> baseMap;

// agentPaths: list of (x,y,z,t)
std::vector<std::vector<std::tuple<int, int, int>>> agentPaths;
std::vector<int> optimalLengths;
std::vector<int> actualLengths;

size_t getPeakMemoryUsage() {
	PROCESS_MEMORY_COUNTERS info;
	if (GetProcessMemoryInfo(GetCurrentProcess(), &info, sizeof(info))) {
		return info.PeakWorkingSetSize; // in bytes
	}
	return 0;
}

#pragma region -------------------- Map accessors (bit-packed) --------------------
static inline bool inBoundsXYZ(int x, int y, int z) {
	return x >= 0 && x < MAP_WIDTH && y >= 0 && y < MAP_HEIGHT && z >= 0 && z < MAP_DEPTH;
}

static inline bool getCell(int x, int y, int z) {
	if (!inBoundsXYZ(x, y, z)) return true; // treat out-of-bounds as occupied
	int linearIndex = z * MAP_WIDTH * MAP_HEIGHT + y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	return (baseMap[mapByteIndex] & (1 << bitIndex));
}

static inline void setCell(int x, int y, int z, bool occupied) {
	if (!inBoundsXYZ(x, y, z)) return; // ignore out-of-bounds
	int linearIndex = z * MAP_WIDTH * MAP_HEIGHT + y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	if (occupied) {
		baseMap[mapByteIndex] |= (1 << bitIndex);
	}
	else {
		baseMap[mapByteIndex] &= ~(1 << bitIndex);
	}
}

static inline void clearMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0);
}

static inline void fillMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0xFF);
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
static inline bool getAgentPositionAtTime(int agentIdx, int t, int& x, int& y, int& z) {
	const auto& path = agentPaths[agentIdx];
	if (path.empty()) return false;

	if (t < path.size()) {
		x = std::get<0>(path[t]);
		y = std::get<1>(path[t]);
		z = std::get<2>(path[t]);
	}
	else {
		return false;
	}
	return true;
}

static bool detectCollision(int x0, int y0, int z0, int x1, int y1, int z1, int t, int ignoreAgentIdx, bool checkEdge) {
	// We move from (x0,y0) at time t to (x1,y1) at time t+1.
	std::tuple<int, int, int> check_prev_pos = { x0, y0, z0 };
	std::tuple<int, int, int> check_future_pos = { x1, y1, z1 };
	for (int a = 0; a < NUM_AGENTS; ++a) {
		if (a == ignoreAgentIdx) continue;
		int a_x_prev, a_y_prev, a_z_prev;
		int a_x_future, a_y_future, a_z_future;
		std::tuple<int, int, int> a_prev_pos, a_future_pos;
		if (!agentPaths[a].empty() && getAgentPositionAtTime(a, t, a_x_prev, a_y_prev, a_z_prev) && getAgentPositionAtTime(a, t + 1, a_x_future, a_y_future, a_z_future)) {
			// quick check to skip distant agents
			if (abs(x0 - a_x_prev) > 2 || abs(y0 - a_y_prev) > 2 || abs(z0 - a_z_prev) > 2) continue;
			a_future_pos = { a_x_future, a_y_future, a_z_future };
			if (check_future_pos == a_future_pos) return true;
			if (!checkEdge) continue;
			if ((x0 + x1 == a_x_prev + a_x_future) && (y0 + y1 == a_y_prev + a_y_future) && (z0 + z1 == a_z_prev + a_z_future)) return true;
		}
	}
	return false;
}
#pragma endregion

#pragma region -------------------- A* --------------------

int heuristicMultiplication = 3;

static const int WaitPenalty = 10;

struct Key {
	int x, y, z, t;
	bool operator==(const Key& o) const {
		return x == o.x && y == o.y && z == o.z && t == o.t;
	}
};

struct KeyHash {
	size_t operator()(const Key& k) const {
		// Simple mix
		size_t h = 1469598103934665603ull;
		auto mix = [&](int v) {
			h ^= static_cast<size_t>(static_cast<uint32_t>(v));
			h *= 1099511628211ull;
			};
		mix(k.x); mix(k.y); mix(k.z), mix(k.t);
		return h;
	}
};

// Octile-based 3D heuristic using integer move costs (10,14,17)
static inline int heuristicCost(int x1, int y1, int z1, int x2, int y2, int z2) {
	int dx = std::abs(x1 - x2);
	int dy = std::abs(y1 - y2);
	int dz = std::abs(z1 - z2);
	// sort so a <= c <= b
	int a = std::min({ dx, dy, dz }); // smallest gives how many 3-axis diagonals we can take
	int b = std::max({ dx, dy, dz }); // largest gives how many straight moves we need after diagonals
	int c = (dx + dy + dz) - a - b; // the remaining one 
	// costs: 3-axis diagonal = 17, 2-axis diagonal = 14, straight = 10
	return 17 * a + 14 * (c - a) + 10 * (b - c);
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
	int d = heuristicCost(sx, sy, sz, ex, ey, ez) / 10; // unscaled steps estimate
	return d * 1.5;
}

static std::list<std::tuple<int, int, int>> reconstructPath(const std::unordered_map<Key, Key, KeyHash>& cameFrom, Key goalKey) {
	std::vector<std::tuple<int, int, int>> rev;
	Key cur = goalKey;
	while (true) {
		rev.emplace_back(cur.x, cur.y, cur.z);
		auto it = cameFrom.find(cur);
		if (it == cameFrom.end()) break;
		cur = it->second;
	}
	std::list<std::tuple<int, int, int>> path;
	for (auto it = rev.rbegin(); it != rev.rend(); ++it) path.push_back(*it);
	return path;
}

static void storeTimedPathForAgent(int agentIndex, const std::list<std::tuple<int, int, int>>& path, int startTime) {
	auto& out = agentPaths[agentIndex];
	out.clear();

	// Fill time [0 .. startTime-1] with start position
	if (!path.empty()) {
		out.resize(startTime, path.front());
	}

	// Then append actual path
	for (const auto& p : path) {
		out.emplace_back(std::get<0>(p), std::get<1>(p), std::get<2>(p));
	}
}

void findPath(int agentIndex, int startX, int startY, int startZ, int endX, int endY, int endZ, int startT, bool multiAgent) {

	//std::cout << "----------------------------------------------------------------------------------------------------------------------------------\n";

	if (getCell(startX, startY, startZ) || getCell(endX, endY, endZ)) { std::cout << "Start or end position is blocked.\n"; return;}

	if (multiAgent) {
		// If starting position is already reserved at time 0 by another agent, fail fast.
		if (detectCollision(startX, startY, startZ, 0, 0, 0, startT, agentIndex, true)) { std::cout << "Starting position is reserved at start time.\n"; return; }
	}

	const int horizon = startT + timeHorizonCap(startX, startY, startZ, endX, endY, endZ);

	std::priority_queue<Node, std::vector<Node>, NodeGreater> open;
	std::unordered_map<Key, int, KeyHash> closed;
	std::unordered_map<Key, Key, KeyHash> cameFrom;

	Key startKey{ startX, startY, startZ, 0 };
	int startH = heuristicMultiplication * heuristicCost(startX, startY, startZ, endX, endY, endZ);
	Node start{ startKey,0, startH };
	open.push(start);
	closed[startKey] = 0;

	// Generate all 3D moves (26 neighbors) + wait (0,0,0)
	struct Move { int dx, dy, dz, cost; };
	std::vector<Move> moves;
	for (int dx = -1; dx <= 1; dx++) {
		for (int dy = -1; dy <= 1; dy++) {
			for (int dz = -1; dz <= 1; dz++) {
				// include wait as well; cost computed below
				if (dx == 0 && dy == 0 && dz == 0) {
					moves.push_back(Move{ 0,0,0,10 + WaitPenalty });
					continue;
				}
				int axes = (dx != 0) + (dy != 0) + (dz != 0);
				int cost = 10;
				if (axes >= 2) cost = 14;
				if (axes >= 3) cost = 17;
				moves.push_back(Move{ dx, dy, dz, cost });
			}
		}
	}

	auto startTimePoint = std::chrono::steady_clock::now();
	const int TIME_LIMIT_MS = 500; // 5 seconds time limit per agent

	while (!open.empty()) {
		auto now = std::chrono::steady_clock::now();
		auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - startTimePoint).count();

		if (elapsed > TIME_LIMIT_MS) {
			std::cout << "Agent " << agentIndex << " timed out\n";
			return; // abort this agent
		}

		Node current = open.top();
		open.pop();

		//std::cout << "Agent " << agentIndex << " exploring (" << current.k.x << "," << current.k.y << "," << current.k.z << "," << current.k.t << ") with g=" << current.g << " and f=" << current.f << "\n";

		// If we popped a worse g than recorded, skip.
		auto foundCurrent = closed.find(current.k);
		if (foundCurrent != closed.end() && current.g > foundCurrent->second) continue;

		// Goal reached (position matches; time can be anything)
		if (current.k.x == endX && current.k.y == endY && current.k.z == endZ) {
			auto path = reconstructPath(cameFrom, current.k);
			if (multiAgent) { optimalLengths[agentIndex] = path.size(); }
			else { actualLengths[agentIndex] = path.size(); }
			// Store timed reservation for this agent starting at t=startT
			storeTimedPathForAgent(agentIndex, path, startT);
			return;
		}

		if (current.k.t >= horizon) continue; // avoid unbounded waiting

		for (const Move& move : moves) {
			int newX = current.k.x + move.dx;
			int newY = current.k.y + move.dy;
			int newZ = current.k.z + move.dz;
			int newT = current.k.t + 1;

			if (!inBoundsXYZ(newX, newY, newZ)) continue;
			if (getCell(newX, newY, newZ)) continue; // static obstacle

			// Dynamic reservations
			if (multiAgent) {
				int realT = startT + current.k.t;
				if (detectCollision(current.k.x, current.k.y, current.k.z, newX, newY, newZ, realT, agentIndex, false)) continue;
			}

			Key newKey{ newX, newY, newZ, newT };

			int newG = current.g + move.cost;

			auto foundNew = closed.find(newKey);
			if (foundNew != closed.end() && newG >= foundNew->second) continue;

			closed[newKey] = newG;
			cameFrom[newKey] = current.k;

			int h = heuristicMultiplication * heuristicCost(newX, newY, newZ, endX, endY, endZ);

			// Tie-breaker: prefer moves that reduce heuristic (small bonus)
			int oldH = heuristicCost(current.k.x, current.k.y, current.k.z, endX, endY, endZ);
			int newH = heuristicCost(newX, newY, newZ, endX, endY, endZ);
			int heuristicDrop = oldH - newH;
			int tieBreaker = std::max(heuristicDrop, -1);

			open.push(Node{ newKey, newG, newG + h + tieBreaker });
		}
	}

	// No path found
	return;
}
#pragma endregion

void writeTuplesToFile(const std::vector<std::tuple<int, int, int>>& data, const std::string& filename, int startT) {
	std::ofstream file(filename);
	if (!file.is_open()) {
		throw std::runtime_error("Could not open file.");
	}

	int t = startT;
	for (const auto& entry : data) {
		file << t++ << " " << std::get<0>(entry) << " " << std::get<1>(entry) << " " << std::get<2>(entry) << "\n";
	}
}

void runSimulation(int width, int height, int agents) {

	// --- 1. Set parameters ---
	MAP_WIDTH = width;
	MAP_HEIGHT = height;
	MAP_DEPTH = 63;
	NUM_AGENTS = agents;

	// --- 2. Allocate map ---
	long long totalCells = (long long)MAP_WIDTH * MAP_HEIGHT * MAP_DEPTH;
	mapBytes = (totalCells + 7) / 8;

	baseMap.clear();
	baseMap.resize(mapBytes, 0);

	// --- 3. Allocate agents ---
	agentPaths.clear();
	agentPaths.resize(NUM_AGENTS);

	// --- 4. Allocate path length trackers ---
	optimalLengths.clear();
	optimalLengths.resize(NUM_AGENTS);
	actualLengths.clear();
	actualLengths.resize(NUM_AGENTS);

	// Initialize baseMap, set obstacles, define agent start/end positions, etc.
	//rectObstacle(0, floor(MAP_HEIGHT / 2), MAP_WIDTH, floor(MAP_HEIGHT / 2));
	//rectClear(floor(MAP_WIDTH / 3) - 2, floor(MAP_HEIGHT / 2), floor(MAP_WIDTH / 3) + 2, floor(MAP_HEIGHT / 2));
	//rectClear(floor(2 * MAP_WIDTH / 3) - 2, floor(MAP_HEIGHT / 2), floor(2 * MAP_WIDTH / 3) + 2, floor(MAP_HEIGHT / 2));

	//int numObstacles = MAP_WIDTH / 50;
	//for (int i = 0; i <= numObstacles; i++) {
	//	rectObstacle(i * MAP_WIDTH / (numObstacles + 1), 20, 0, i * MAP_WIDTH / (numObstacles + 1), MAP_HEIGHT - 20, MAP_DEPTH - 1);
	//}

	srand(time(NULL));

	bool requiresRerun = false;

	// Call findPath for each agent as needed.
	// Lambda that times the 2D findPath and prints path length + elapsed ms
	auto time_and_run = [&](int idx, int sx, int sy, int sz, int ex, int ey, int ez, int sT ){
		using namespace std::chrono;
		findPath(idx, sx, sy, sz, ex, ey, ez, sT, false);
		agentPaths[idx].clear(); // clear path to reuse for multi-agent run
		auto t0 = high_resolution_clock::now();
		findPath(idx, sx, sy, sz, ex, ey, ez, sT, true);
		if (agentPaths[idx].empty()) { requiresRerun = true; }
		auto t1 = high_resolution_clock::now();
		auto us = duration_cast<microseconds>(t1 - t0).count();
		std::cout << "Agent " << idx << " path length: " << agentPaths[idx].size() << "  (time: " << us << " us)\n";
		/*try {
			writeTuplesToFile(agentPaths[idx], "agents/agent_" + std::to_string(idx) + "_path.txt", sT);
		}
		catch (const std::exception& e) {
			std::cerr << "File error: " << e.what() << std::endl;
		}*/
		};
	//single goal
	int goalX = rand() % MAP_WIDTH;
	int goalY = MAP_HEIGHT - (rand() % 30) - 1;

	auto fullStart = std::chrono::high_resolution_clock::now();
	for (int i = 0; i < NUM_AGENTS; ++i) {
		int startx = rand() % (MAP_WIDTH - 1);
		int starty = (rand() % 10) + 1;
		int endx = rand() % (MAP_WIDTH - 1);
		int endy = MAP_HEIGHT - (rand() % 10) - 1;
		int startt = rand() % 30 + 1;
		//std::cout << "(" << startx << "," << starty << ")\n";
		time_and_run(i, startx, starty, 0, endx, endy, MAP_DEPTH - 1, startt);
		if (requiresRerun) { requiresRerun = false; --i; }
	}
	auto fullEnd = std::chrono::high_resolution_clock::now();
	auto fullUs = std::chrono::duration_cast<std::chrono::microseconds>(fullEnd - fullStart).count();
	std::cout << "Total time for all agents: " << fullUs << " us\n";

	size_t peak = getPeakMemoryUsage();
	std::cout << "Peak memory usage: "
		<< peak << " bytes, "
		<< peak / 1024 << " KB, "
		<< peak / (1024.0 * 1024.0) << " MB\n";
}

int main(int argc, char* argv[]) {
	// --- 1. Validate input ---

	if (argc < 4) {
		std::cerr << "Usage: " << argv[0] << " <width> <height> <agents>\n";
		return 1;
	}

	int width = std::stoi(argv[1]);
	int height = std::stoi(argv[2]);
	int agents = std::stoi(argv[3]);

	// --- 2. Run simulation with timing ---
	auto start = std::chrono::high_resolution_clock::now();

	runSimulation(width, height, agents);

	auto end = std::chrono::high_resolution_clock::now();
	double runtime = std::chrono::duration<double>(end - start).count();

	// --- 3. Collect Data ---
	size_t memory = getPeakMemoryUsage();

	int pathSum = 0;
	int optimalPathSum = 0;
	int makespan = 0;

	for (int i = 0; i < NUM_AGENTS; ++i) {
		makespan = std::max(makespan, actualLengths[i]);
		pathSum += actualLengths[i];
		optimalPathSum += optimalLengths[i];
	}

	int pathOptimalityPercent = optimalPathSum > 0 ? static_cast<int>(round(100.0 * pathSum / optimalPathSum)) : 100;

	// --- 4. Append results to CSV ---
	std::ofstream file("results.csv", std::ios::app);
	if (!file) {
		std::cerr << "Error opening results.csv\n";
		return 1;
	}

	file << width << ","
		<< height << ","
		<< agents << ","
		<< runtime << ","
		<< memory << ","
		<< pathOptimalityPercent << ","
		<< makespan << "\n";

	file.close();

	// --- 5. Optional console output ---
	std::cout << "Done: "
		<< width << "x" << height
		<< ", agents=" << agents
		<< ", time=" << runtime << "s"
		<< ", memory=" << memory << " bytes\n";

	return 0;
}
// 2D single agent
/*
#pragma region 2D Single Agent Pathfinding A* Search
const int MAP_WIDTH = 40;
const int MAP_HEIGHT = 40;
const int mapBytes = ((MAP_WIDTH * MAP_HEIGHT) + 7) / 8;

std::array<uint8_t, mapBytes> baseMap;

std::list<std::tuple<int, int>> agentPath;

#pragma region -------------------- Map accessors (bit-packed) --------------------
static inline bool inBoundsXY(int x, int y) {
	return x >= 0 && x < MAP_WIDTH && y >= 0 && y < MAP_HEIGHT;
}

static inline bool getCell(int x, int y) {
	if (!inBoundsXY(x, y)) return true; // treat out-of-bounds as occupied
	int linearIndex = y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	return (baseMap[mapByteIndex] & (1 << bitIndex));
}

static inline void setCell(int x, int y, bool occupied) {
	if (!inBoundsXY(x, y)) return; // ignore out-of-bounds
	int linearIndex = y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	if (occupied) {
		baseMap[mapByteIndex] |= (1 << bitIndex);
	} else {
		baseMap[mapByteIndex] &= ~(1 << bitIndex);
	}
}

static inline void clearMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0);
}

static inline void fillMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0xFF);
}

static inline void rectObstacle(int x0, int y0, int x1, int y1) {
	for (int y = y0; y <= y1; ++y) {
		for (int x = x0; x <= x1; ++x) {
			setCell(x, y, true);
		}
	}
}

static inline void rectClear(int x0, int y0, int x1, int y1) {
	for (int y = y0; y <= y1; ++y) {
		for (int x = x0; x <= x1; ++x) {
			setCell(x, y, false);
		}
	}
}
#pragma endregion

#pragma region -------------------- A* --------------------

int heuristicMultiplication = 1;
static const int WaitPenalty = 0; // extra wait penalty

struct Key {
	int x, y;
	bool operator==(const Key& o) const {
		return x == o.x && y == o.y;
	}
};

struct KeyHash {
	size_t operator()(const Key& k) const {
		// Simple mix
		size_t h = 1469598103934665603ull;
		auto mix = [&](int v) {
			h ^= static_cast<size_t>(static_cast<uint32_t>(v));
			h *= 1099511628211ull;
			};
		mix(k.x); mix(k.y);
		return h;
	}
};

// Diagonal-aware3D heuristic using integer move costs (10,14,17)
static inline int heuristicCost(int x1, int y1, int x2, int y2) {
	int dx = std::abs(x1 - x2);
	int dy = std::abs(y1 - y2);
	// sort so a <= b <= c
	int a = std::min({ dx, dy });
	int b = std::max({ dx, dy });
	// costs:2-axis diagonal =14, straight =10
	return 141 * a + 100 * (b - a);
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
	int d = heuristicCost(sx, sy, ex, ey) / 10; // unscaled steps estimate
	return d + (MAP_WIDTH + MAP_HEIGHT) / 6 + 20;
}

static std::list<std::tuple<int, int>> reconstructPath( const std::unordered_map<Key, Key, KeyHash>& cameFrom, Key goalKey){
	std::vector<std::tuple<int, int>> rev;
	Key cur = goalKey;
	while (true) {
		rev.emplace_back(cur.x, cur.y);
		auto it = cameFrom.find(cur);
		if (it == cameFrom.end()) break;
		cur = it->second;
	}
	std::list<std::tuple<int, int>> path;
	for (auto it = rev.rbegin(); it != rev.rend(); ++it) path.push_back(*it);
	return path;
}

void findPath(int agentIndex, int startX, int startY, int endX, int endY) {

	if (getCell(startX, startY) || getCell(endX, endY)) return;

	std::priority_queue<Node, std::vector<Node>, NodeGreater> open;
	std::unordered_map<Key, int, KeyHash> closed;
	std::unordered_map<Key, Key, KeyHash> cameFrom;

	Key startKey{ startX, startY };
	int startH = heuristicMultiplication * heuristicCost(startX, startY, endX, endY);
	Node start{ startKey,0, startH };
	open.push(start);
	closed[startKey] = 0;

	// Generate all3D moves (26 neighbors) + wait (0,0,0)
	struct Move { int dx, dy, dz, cost; };
	std::vector<Move> moves;
	for (int dx = -1; dx <= 1; ++dx) {
		for (int dy = -1; dy <= 1; ++dy) {
			// include wait as well; cost computed below
			if (dx == 0 && dy == 0) {
				continue;
			}
			int axes = (dx != 0) + (dy != 0);
			int cost = 100;
			if (axes == 2) cost = 141;
			moves.push_back(Move{ dx, dy, cost });
		}
	}

	while (!open.empty()) {
		Node current = open.top();
		open.pop();

		// If we popped a worse g than recorded, skip.
		auto foundCurrent = closed.find(current.k);
		if (foundCurrent != closed.end() && current.g > foundCurrent->second) continue;

		// Goal reached (position matches; time can be anything)
		if (current.k.x == endX && current.k.y == endY) {
			auto path = reconstructPath(cameFrom, current.k);
			agentPath = path;
			return;
		}

		for (const Move& move : moves) {
			int newX = current.k.x + move.dx;
			int newY = current.k.y + move.dy;

			if (!inBoundsXY(newX, newY)) continue;
			if (getCell(newX, newY)) continue; // static obstacle

			Key newKey{ newX, newY };

			int newG = current.g + move.cost;

			auto foundNew = closed.find(newKey);
			if (foundNew != closed.end() && newG >= foundNew->second) continue;

			closed[newKey] = newG;
			cameFrom[newKey] = current.k;

			int h = heuristicMultiplication * heuristicCost(newX, newY, endX, endY);

			// Tie-breaker: prefer moves that reduce heuristic (small bonus)
			int oldH = heuristicCost(current.k.x, current.k.y, endX, endY);
			int newH = heuristicCost(newX, newY, endX, endY);
			int heuristicDrop = oldH - newH;
			int tieBreaker = -std::min(heuristicDrop, 1);

			open.push(Node{ newKey, newG, newG + h + tieBreaker });
		}
	}

	// No path found
	return;
}
#pragma endregion

void writeTuplesToFile(const std::list<std::tuple<int, int>>& data, const std::string& filename) {
	std::ofstream file(filename);
	if (!file.is_open()) {
		throw std::runtime_error("Could not open file.");
	}

	for (const auto& entry : data) {
		file << std::get<0>(entry) << " " << std::get<1>(entry) << "\n";
	}
}

int main() {
	// Initialize baseMap, set obstacles, define agent start/end positions, etc.
	clearMap();
	rectObstacle(21, floor(MAP_HEIGHT/2), 40, floor(MAP_HEIGHT/2));
	rectObstacle(0, floor(MAP_HEIGHT / 2), 19, floor(MAP_HEIGHT / 2));
	
	// Call findPath for each agent as needed.
	// Lambda that times the 2D findPath and prints path length + elapsed ms
	auto time_and_run = [&](int idx, int sx, int sy, int ex, int ey) {
		using namespace std::chrono;
		auto t0 = high_resolution_clock::now();
		findPath(idx, sx, sy, ex, ey);
		auto t1 = high_resolution_clock::now();
		auto us = duration_cast<microseconds>(t1 - t0).count();
		std::cout << "Agent " << idx << " path length: " << agentPath.size() << "  (time: " << us << " us)\n";
		};
	time_and_run(0, 1, 1, 20, MAP_HEIGHT - 1);
	writeTuplesToFile(agentPath, "agent_0_path.txt");


	// Output or utilize the paths stored in agentPaths as needed.
	//for (int i = 0; i < NUM_AGENTS; ++i) {
		//writeTuplesToFile(agentPaths[i], "agent_" + std::to_string(i) + "_path.txt");
		//std::cout << "Agent " << i << " path:\n";
		//for (const auto& step : agentPaths[i]) {
			//std::cout << "(" << std::get<0>(step) << ", " << std::get<1>(step) << ", " << std::get<2>(step) << ", " << std::get<3>(step) << ")\n";
		//}
	//}
	return 0;
}
#pragma endregion
*/
// 2D Multi agent
/*
#pragma region 3D Multiple Agent Pathfinding with Bit-Packed Map and A* Search
const int MAP_WIDTH = 50;
const int MAP_HEIGHT = 50;
const int mapBytes = ((MAP_WIDTH * MAP_HEIGHT) + 7) / 8;

std::array<uint8_t, mapBytes> baseMap;

const int NUM_AGENTS = 20;

std::array<std::vector<std::tuple<int, int>>, NUM_AGENTS> agentPaths;

#pragma region -------------------- Map accessors (bit-packed) --------------------
static inline bool inBoundsXY(int x, int y) {
	return x >= 0 && x < MAP_WIDTH && y >= 0 && y < MAP_HEIGHT;
}

static inline bool getCell(int x, int y) {
	if (!inBoundsXY(x, y)) return true; // treat out-of-bounds as occupied
	int linearIndex = y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	return (baseMap[mapByteIndex] & (1 << bitIndex));
}

static inline void setCell(int x, int y, bool occupied) {
	if (!inBoundsXY(x, y)) return; // ignore out-of-bounds
	int linearIndex = y * MAP_WIDTH + x;
	int mapByteIndex = linearIndex >> 3;
	int bitIndex = linearIndex & 7;
	if (occupied) {
		baseMap[mapByteIndex] |= (1 << bitIndex);
	}
	else {
		baseMap[mapByteIndex] &= ~(1 << bitIndex);
	}
}

static inline void clearMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0);
}

static inline void fillMap() {
	std::fill(baseMap.begin(), baseMap.end(), 0xFF);
}

static inline void rectObstacle(int x0, int y0, int x1, int y1) {
	for (int y = y0; y <= y1; ++y) {
		for (int x = x0; x <= x1; ++x) {
			setCell(x, y, true);
		}
	}
}

static inline void rectClear(int x0, int y0, int x1, int y1) {
	for (int y = y0; y <= y1; ++y) {
		for (int x = x0; x <= x1; ++x) {
			setCell(x, y, false);
		}
	}
}
#pragma endregion

#pragma region -------------------- Reservation helpers --------------------
static inline bool getAgentPositionAtTime(int agentIdx, int t, int& x, int& y) {
	const auto& path = agentPaths[agentIdx];
	if (path.empty()) return false;

	if (t < path.size()) {
		x = std::get<0>(path[t]);
		y = std::get<1>(path[t]);
	}
	else {
		return false;
	}
	return true;
}

static bool xCrossCheck(std::tuple<int, int> ap, std::tuple<int, int> af, std::tuple<int, int> bp, std::tuple<int, int> bf) {
	int apx = std::get<0>(ap), apy = std::get<1>(ap);
	int afx = std::get<0>(af), afy = std::get<1>(af);
	int bpx = std::get<0>(bp), bpy = std::get<1>(bp);
	int bfx = std::get<0>(bf), bfy = std::get<1>(bf);

	// same midpoint means crossing
	return (apx + afx == bpx + bfx) && (apy + afy == bpy + bfy);
}

static bool isEdgeSwapReserved(int x0, int y0, int x1, int y1, int t, int ignoreAgentIdx, bool checkEdge) {
	// We move from (x0,y0) at time t to (x1,y1) at time t+1.
	std::tuple<int, int> check_prev_pos = { x0, y0 };
	std::tuple<int, int> check_future_pos = { x1, y1 };
	for (int a = 0; a < NUM_AGENTS; ++a) {
		if (a == ignoreAgentIdx) continue;
		int a_x_prev, a_y_prev;
		int a_x_future, a_y_future;
		std::tuple<int, int> a_prev_pos, a_future_pos;
		if (!agentPaths[a].empty() && getAgentPositionAtTime(a, t, a_x_prev, a_y_prev) && getAgentPositionAtTime(a, t + 1, a_x_future, a_y_future)) {
			// Edge swap conflict
			if (abs(x0 - a_x_prev) > 1 || abs(y0 - a_y_prev) > 1) continue; // quick check to skip distant agents
			a_prev_pos = { a_x_prev, a_y_prev };
			a_future_pos = { a_x_future, a_y_future };
			if (check_future_pos == a_future_pos) return true;
			if (!checkEdge) continue;

			if ((a_prev_pos == check_future_pos) && (check_prev_pos == a_future_pos)) return true;
			if (xCrossCheck(check_prev_pos, check_future_pos, a_prev_pos, a_future_pos)) return true;
		}
	}
	return false;
}
#pragma endregion

#pragma region -------------------- A* --------------------

int heuristicMultiplication = 3;

static const int WaitPenalty = 0; // no extra wait penalty

struct Key {
	int x, y, t;
	bool operator==(const Key& o) const {
		return x == o.x && y == o.y && t == o.t;
	}
};

struct KeyHash {
	size_t operator()(const Key& k) const {
		// Simple mix
		size_t h = 1469598103934665603ull;
		auto mix = [&](int v) {
			h ^= static_cast<size_t>(static_cast<uint32_t>(v));
			h *= 1099511628211ull;
			};
		mix(k.x); mix(k.y); mix(k.t);
		return h;
	}
};

// Diagonal-aware3D heuristic using integer move costs (10,14,17)
static inline int heuristicCost(int x1, int y1, int x2, int y2) {
	int dx = std::abs(x1 - x2);
	int dy = std::abs(y1 - y2);
	// sort so a <= b
	int a = std::min({ dx, dy });
	int b = std::max({ dx, dy });
	// costs: 2-axis diagonal = 14, straight = 10
	return 14 * a + 10 * (b - a);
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
static inline int timeHorizonCap(int sx, int sy, int ex, int ey) {
	int d = heuristicCost(sx, sy, ex, ey) / 10; // unscaled steps estimate
	return d + 15;
}

static std::list<std::tuple<int, int>> reconstructPath( const std::unordered_map<Key, Key, KeyHash>& cameFrom, Key goalKey){
	std::vector<std::tuple<int, int>> rev;
	Key cur = goalKey;
	while (true) {
		rev.emplace_back(cur.x, cur.y);
		auto it = cameFrom.find(cur);
		if (it == cameFrom.end()) break;
		cur = it->second;
	}
	std::list<std::tuple<int, int>> path;
	for (auto it = rev.rbegin(); it != rev.rend(); ++it) path.push_back(*it);
	return path;
}

static void storeTimedPathForAgent(int agentIndex, const std::list<std::tuple<int, int>>& path, int startTime) {
	auto& out = agentPaths[agentIndex];
	out.clear();

	// Fill time [0 .. startTime-1] with start position
	if (!path.empty()) {
		out.resize(startTime, path.front());
	}

	// Then append actual path
	for (const auto& p : path) {
		out.emplace_back(std::get<0>(p), std::get<1>(p));
	}
}

void findPath(int agentIndex, int startX, int startY, int endX, int endY, int startT) {

	if (getCell(startX, startY) || getCell(endX, endY)) return;

	// If starting position is already reserved at time 0 by another agent, fail fast.
	if (isEdgeSwapReserved(startX, startY, 0, 0, startT, agentIndex, true)) return;

	const int horizon = startT + timeHorizonCap(startX, startY, endX, endY);

	std::priority_queue<Node, std::vector<Node>, NodeGreater> open;
	std::unordered_map<Key, int, KeyHash> closed;
	std::unordered_map<Key, Key, KeyHash> cameFrom;

	Key startKey{ startX, startY, 0 };
	int startH = heuristicMultiplication * heuristicCost(startX, startY, endX, endY);
	Node start{ startKey,0, startH };
	open.push(start);
	closed[startKey] = 0;

	// Generate all 2D moves (8 neighbors) + wait (0,0)
	struct Move { int dx, dy, cost; };
	std::vector<Move> moves;
	for (int dx = -1; dx <= 1; ++dx) {
		for (int dy = -1; dy <= 1; ++dy) {
			// include wait as well; cost computed below
			if (dx == 0 && dy == 0) {
				moves.push_back(Move{ 0,0,10 + WaitPenalty });
				continue;
			}
			int axes = (dx != 0) + (dy != 0);
			int cost = 10;
			if (axes == 2) cost = 14;
			moves.push_back(Move{ dx, dy, cost });
		}
	}

	while (!open.empty()) {
		Node current = open.top();
		open.pop();

		// If we popped a worse g than recorded, skip.
		auto foundCurrent = closed.find(current.k);
		if (foundCurrent != closed.end() && current.g > foundCurrent->second) continue;

		// Goal reached (position matches; time can be anything)
		if (current.k.x == endX && current.k.y == endY) {
			auto path = reconstructPath(cameFrom, current.k);
			// Store timed reservation for this agent starting at t=startT
			storeTimedPathForAgent(agentIndex, path, startT);
			return;
		}

		if (current.k.t >= horizon) continue; // avoid unbounded waiting

		for (const Move& move : moves) {
			int newX = current.k.x + move.dx;
			int newY = current.k.y + move.dy;
			int newT = current.k.t + 1;

			if (!inBoundsXY(newX, newY)) continue;
			if (getCell(newX, newY)) continue; // static obstacle

			// Dynamic reservations
			int realT = startT + newT;
			int realT_prev = startT + current.k.t;
			if (isEdgeSwapReserved(current.k.x, current.k.y, newX, newY, realT_prev, agentIndex, false)) continue;

			Key newKey{ newX, newY, newT };

			int newG = current.g + move.cost;

			auto foundNew = closed.find(newKey);
			if (foundNew != closed.end() && newG >= foundNew->second) continue;

			closed[newKey] = newG;
			cameFrom[newKey] = current.k;

			int h = heuristicMultiplication * heuristicCost(newX, newY, endX, endY);

			// Tie-breaker: prefer moves that reduce heuristic (small bonus)
			int oldH = heuristicCost(current.k.x, current.k.y, endX, endY);
			int newH = heuristicCost(newX, newY, endX, endY);
			int heuristicDrop = oldH - newH;
			int tieBreaker = std::max(heuristicDrop, -1);

			open.push(Node{ newKey, newG, newG + h + tieBreaker });
		}
	}

	// No path found
	return;
}
#pragma endregion

void writeTuplesToFile(const std::vector<std::tuple<int, int>>& data, const std::string& filename, int startT) {
	std::ofstream file(filename);
	if (!file.is_open()) {
		throw std::runtime_error("Could not open file.");
	}

	int t = startT;
	for (const auto& entry : data) {
		file << t++ << " " << std::get<0>(entry) << " " << std::get<1>(entry) << "\n";
	}
}

int main() {
	// Initialize baseMap, set obstacles, define agent start/end positions, etc.
	clearMap();
	//rectObstacle(0, floor(MAP_HEIGHT / 2), MAP_WIDTH, floor(MAP_HEIGHT / 2));
	//rectClear(floor(MAP_WIDTH / 3) - 2, floor(MAP_HEIGHT / 2), floor(MAP_WIDTH / 3) + 2, floor(MAP_HEIGHT / 2));
	//rectClear(floor(2 * MAP_WIDTH / 3) - 2, floor(MAP_HEIGHT / 2), floor(2 * MAP_WIDTH / 3) + 2, floor(MAP_HEIGHT / 2));
	int numObstacles = 4;
	for (int i = 0; i <= numObstacles; i++) {
		rectObstacle(i * MAP_WIDTH/(numObstacles+1), 10, i * MAP_WIDTH / (numObstacles+1), MAP_HEIGHT - 10);
	}
	
	srand(time(NULL));

	// Call findPath for each agent as needed.
	// Lambda that times the 2D findPath and prints path length + elapsed ms
	auto time_and_run = [&](int idx, int sx, int sy, int ex, int ey, int sT) {
		using namespace std::chrono;
		auto t0 = high_resolution_clock::now();
		findPath(idx, sx, sy, ex, ey, sT);
		auto t1 = high_resolution_clock::now();
		auto us = duration_cast<microseconds>(t1 - t0).count();
		std::cout << "Agent " << idx << " path length: " << agentPaths[idx].size() << "  (time: " << us << " us)\n";
		writeTuplesToFile(agentPaths[idx], "agent_" + std::to_string(idx) + "_path.txt", sT);
		};

	//single goal
	int goalX = rand() % MAP_WIDTH;
	int goalY = MAP_HEIGHT - rand() % 20;

	for (int i = 0; i < NUM_AGENTS; ++i) {
		time_and_run(i, rand() % 50, rand() % 10, goalX, goalY, 0);
	}
	return 0;
}
#pragma endregion*/