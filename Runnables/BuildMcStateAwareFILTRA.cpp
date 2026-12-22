#include <iostream>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>
#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/Graph/Graph.h"
#include "Algorithms/RAPTOR/FILTRA/McStateAwareShortcutSearch.h"
// Build three-criteria (arrival time, walking time, trips) state-aware FILTRA shortcuts.
// Usage: BuildMcStateAwareFILTRA <in> <out|-> <radius> <threads> [sampleEvery]
// With sampleEvery = k only every k-th stop is used as a source (for time estimates).
int main(int argc, char** argv) {
    if (argc < 5) { std::cout << "Usage: BuildMcStateAwareFILTRA <in> <out|-> <radius> <threads> [sampleEvery]" << std::endl; return 1; }
    RAPTOR::Data data(argv[1]);
    data.useImplicitDepartureBufferTimes();
    data.sortTransferGraphEdgesByTravelTime();
    const int radius = std::stoi(argv[3]);
    const int threads = std::stoi(argv[4]);
    const size_t sampleEvery = (argc > 5) ? std::stoul(argv[5]) : 1;
    using Search = RAPTOR::FILTRA::McStateAwareShortcutSearch;
    Search::ShortcutMap shortcuts;
    const auto t0 = std::chrono::steady_clock::now();
    std::atomic<size_t> next(0), departures(0);
    std::mutex mutex;
    std::vector<std::thread> pool;
    const size_t n = data.numberOfStops();
    for (int t = 0; t < threads; t++) {
        pool.emplace_back([&]() {
            Search::ShortcutMap local;
            Search search(data, local, radius);
            while (true) {
                const size_t i = next.fetch_add(1);
                if (i >= n) break;
                if (i % sampleEvery != 0) continue;
                search.run(StopId(i));
                if (i % 1000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  stop " << i << "/" << n << "  " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "s" << std::endl; }
            }
            departures += search.getNumberOfDepartures();
            std::lock_guard<std::mutex> lock(mutex);
            for (const auto& [key, travelTime] : local) shortcuts.emplace(key, travelTime);
        });
    }
    for (std::thread& thread : pool) thread.join();
    std::cout << "departures: " << departures << "  build time: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "s" << std::endl;
    DynamicTransferGraph shortcutGraph;
    shortcutGraph.addVertices(data.numberOfStops());
    for (const Vertex v : shortcutGraph.vertices()) shortcutGraph.set(Coordinates, v, data.transferGraph.get(Coordinates, v));
    for (const auto& [key, travelTime] : shortcuts) {
        shortcutGraph.addEdge(Vertex(key >> 32), Vertex(key & 0xFFFFFFFFu)).set(TravelTime, travelTime);
    }
    Graph::move(std::move(shortcutGraph), data.transferGraph);
    data.dontUseImplicitDepartureBufferTimes();
    Graph::printInfo(data.transferGraph);
    if (std::string(argv[2]) != "-") data.serialize(argv[2]);
    return 0;
}
