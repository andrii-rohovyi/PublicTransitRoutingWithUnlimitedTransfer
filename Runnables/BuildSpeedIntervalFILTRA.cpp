#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "Helpers/IO/Serialization.h"
#include "Algorithms/RAPTOR/FILTRA/SpeedIntervalShortcutSearch.h"

// FILTRA shortcuts annotated with transfer speeds.
// Usage: BuildSpeedIntervalFILTRA <distance graph> <output|-> <threads> <sampleEvery> <cells|points> <v_0> <v_1> ... <v_k>   (km/h, increasing)
//
// The input is a one-hop RAPTOR network whose footpath travel times are distances in metres
// (BuildOneHopGraph with speed 3.6). The travel time of an edge at speed v is ceil(distance / v).
//   cells:  one search per speed cell [v_i, v_i+1]; bit i of an edge is set if the edge may be
//           required at some speed inside the cell (superset, valid for every speed of the cell).
//   points: one search per speed v_i; bit i is set if the edge is required at exactly that speed.
// The output holds the speeds and one bit mask per edge (edge ids of the input graph).
inline int travelTime(const int distance, const double speedInKMH) noexcept {
    return int(std::ceil(distance * 3.6 / speedInKMH - 1e-9));
}

int main(int argc, char** argv) {
    if (argc < 8) { std::cout << "Usage: BuildSpeedIntervalFILTRA <distance graph> <output|-> <threads> <sampleEvery> <cells|points> <v_0> <v_1> ... (km/h)" << std::endl; return 1; }
    RAPTOR::Data data(argv[1]);
    data.useImplicitDepartureBufferTimes();
    const int threads = std::stoi(argv[3]);
    const size_t sampleEvery = std::stoul(argv[4]);
    const bool points = (std::string(argv[5]) == "points");
    std::vector<double> speeds;
    for (int i = 6; i < argc; i++) speeds.emplace_back(std::stod(argv[i]));
    const size_t numberOfSearches = points ? speeds.size() : speeds.size() - 1;
    if (numberOfSearches > 32) { std::cout << "at most 32 searches" << std::endl; return 1; }

    const size_t numEdges = data.transferGraph.numEdges();
    std::vector<int> distance(numEdges);
    for (const Vertex from : data.transferGraph.vertices()) {
        for (const Edge edge : data.transferGraph.edgesFrom(from)) distance[edge] = data.transferGraph.get(TravelTime, edge);
    }
    std::cout << "stops: " << data.numberOfStops() << "  footpath edges: " << numEdges << "  mode: " << argv[5] << std::endl;

    std::vector<uint32_t> masks(numEdges, 0);
    const size_t n = data.numberOfStops();
    for (size_t s = 0; s < numberOfSearches; s++) {
        const double slowSpeed = speeds[s];
        const double fastSpeed = points ? speeds[s] : speeds[s + 1];
        std::vector<int> fast(numEdges), slow(numEdges);
        for (size_t e = 0; e < numEdges; e++) {
            fast[e] = travelTime(distance[e], fastSpeed);
            slow[e] = travelTime(distance[e], slowSpeed);
        }
        const auto start = std::chrono::steady_clock::now();
        std::vector<uint8_t> needed(numEdges, 0);
        std::atomic<size_t> next(0);
        std::mutex mutex;
        std::vector<std::thread> pool;
        for (int t = 0; t < threads; t++) {
            pool.emplace_back([&]() {
                std::vector<uint8_t> local(numEdges, 0);
                RAPTOR::FILTRA::SpeedIntervalShortcutSearch search(data, fast, slow, local);
                while (true) {
                    const size_t i = next.fetch_add(1);
                    if (i >= n) break;
                    if (i % sampleEvery != 0) continue;
                    search.run(StopId(i));
                }
                std::lock_guard<std::mutex> lock(mutex);
                for (size_t e = 0; e < numEdges; e++) needed[e] |= local[e];
            });
        }
        for (std::thread& thread : pool) thread.join();
        size_t count = 0;
        for (size_t e = 0; e < numEdges; e++) {
            if (!needed[e]) continue;
            count++;
            masks[e] |= (1u << s);
        }
        std::cout << "speed [" << slowSpeed << ", " << fastSpeed << "] km/h: " << count << " edges  ("
                  << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << " s)" << std::endl;
    }

    //How do the speeds at which an edge is needed look like?
    size_t any = 0, single = 0, several = 0, hull = 0, bits = 0;
    for (const uint32_t mask : masks) {
        if (mask == 0) continue;
        any++;
        int runs = 0, first = -1, last = -1;
        for (size_t s = 0; s < numberOfSearches; s++) {
            if (!(mask & (1u << s))) continue;
            bits++;
            if (first < 0) first = s;
            if (s == 0 || !(mask & (1u << (s - 1)))) runs++;
            last = s;
        }
        hull += last - first + 1;
        if (runs == 1) single++; else several++;
    }
    std::cout << "edges needed at some speed: " << any << "  single interval: " << single << "  several intervals: " << several
              << "  (" << (any ? 100.0 * several / any : 0) << "%)" << std::endl;
    std::cout << "sum over searches of needed edges: " << bits << "  after closing the gaps (one interval per edge): " << hull
              << "  (+" << (bits ? 100.0 * (hull - bits) / bits : 0) << "%)" << std::endl;
    if (std::string(argv[2]) != "-") IO::serialize(argv[2], speeds, masks);
    return 0;
}
