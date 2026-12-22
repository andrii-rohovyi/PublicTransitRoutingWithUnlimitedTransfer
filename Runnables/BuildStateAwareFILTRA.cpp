#include <iostream>
#include <string>
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>
#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/Graph/Graph.h"
#include "Algorithms/RAPTOR/FILTRA/StateAwareShortcutSearch.h"
// Build state-aware FILTRA shortcuts.
// Usage: BuildStateAwareFILTRA <in> <out|-> <radius> <threads> [singleSource traceOrigin traceDest]
int main(int argc, char** argv) {
    if (argc < 5) { std::cout << "Usage: BuildStateAwareFILTRA <in> <out|-> <radius> <threads> [source traceOrigin traceDest]" << std::endl; return 1; }
    RAPTOR::Data data(argv[1]);
    data.useImplicitDepartureBufferTimes();
    data.sortTransferGraphEdgesByTravelTime();
    const int radius = std::stoi(argv[3]);
    const int threads = std::stoi(argv[4]);
    DynamicTransferGraph shortcutGraph;
    shortcutGraph.addVertices(data.numberOfStops());
    for (const Vertex v : shortcutGraph.vertices()) shortcutGraph.set(Coordinates, v, data.transferGraph.get(Coordinates, v));
    const auto t0 = std::chrono::steady_clock::now();
    if (argc > 5) {
        RAPTOR::FILTRA::StateAwareShortcutSearch search(data, shortcutGraph, radius);
        if (argc > 7) { search.traceOrigin = StopId(std::stoi(argv[6])); search.traceDest = StopId(std::stoi(argv[7])); }
        search.run(StopId(std::stoi(argv[5])));
        std::cout << "departures: " << search.getNumberOfDepartures() << "  shortcuts from this source: " << shortcutGraph.numEdges()
                  << "  time: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "s" << std::endl;
        if (argc > 7) std::cout << "shortcut generated: " << (shortcutGraph.hasEdge(Vertex(std::stoi(argv[6])), Vertex(std::stoi(argv[7]))) ? "YES" : "NO") << std::endl;
        return 0;
    }
    std::atomic<size_t> next(0), departures(0);
    std::mutex mutex;
    std::vector<std::thread> pool;
    const size_t n = data.numberOfStops();
    for (int t = 0; t < threads; t++) {
        pool.emplace_back([&]() {
            DynamicTransferGraph local = shortcutGraph;
            RAPTOR::FILTRA::StateAwareShortcutSearch search(data, local, radius);
            while (true) {
                const size_t i = next.fetch_add(1);
                if (i >= n) break;
                search.run(StopId(i));
                if (i % 1000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  stop " << i << "/" << n << "  " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "s" << std::endl; }
            }
            departures += search.getNumberOfDepartures();
            std::lock_guard<std::mutex> lock(mutex);
            for (const Vertex from : local.vertices()) {
                for (const Edge edge : local.edgesFrom(from)) {
                    const Vertex to = local.get(ToVertex, edge);
                    if (!shortcutGraph.hasEdge(from, to)) shortcutGraph.addEdge(from, to).set(TravelTime, local.get(TravelTime, edge));
                }
            }
        });
    }
    for (std::thread& thread : pool) thread.join();
    std::cout << "departures: " << departures << "  build time: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "s" << std::endl;
    Graph::move(std::move(shortcutGraph), data.transferGraph);
    data.dontUseImplicitDepartureBufferTimes();
    Graph::printInfo(data.transferGraph);
    if (std::string(argv[2]) != "-") data.serialize(argv[2]);
    return 0;
}
