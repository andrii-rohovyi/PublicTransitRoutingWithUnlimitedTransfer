#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/TripBased/Data.h"
#include "DataStructures/Graph/Graph.h"

#ifndef _OPENMP
// The original builder header contains OpenMP drivers that are not used here.
inline void omp_set_num_threads(int) {}
inline int omp_get_thread_num() {return 0;}
inline int omp_get_num_threads() {return 1;}
inline int numberOfCores() {return 1;}
inline void pinThreadToCoreId(int) {}
#endif
#include "Algorithms/TripBased/Preprocessing/StopEventGraphBuilder.h"
#include "Algorithms/TripBased/Preprocessing/FILTRAShortcutSearch.h"
#include "Algorithms/TripBased/Preprocessing/FILTRATieKeepingShortcutSearch.h"

// Builds Trip-Based data (event-to-event transfers) for a one-hop footpath graph.
// Usage: BuildEventFILTRA <raptor input> <trip-based output|-> <radius> <threads> <filtra|filtra-ties|filtra-ties-shortwalk|original> [sampleEvery]
//   filtra:   one-hop state-aware variant of the event-to-event ULTRA shortcut search (canonical parents, self-pruning)
//   filtra-ties: independent search per departure time that keeps all tied transfers
//   filtra-ties-shortwalk: same, but among equally fast journeys only those with the least walking are kept
//   original: transfer generation and reduction of the original Trip-Based algorithm
// Footpath edges longer than the radius are removed from the input first.
// With sampleEvery = k only every k-th stop (filtra) or trip (original) is processed (for time estimates).
using Clock = std::chrono::steady_clock;

inline double seconds(const Clock::time_point start) {
    return std::chrono::duration<double>(Clock::now() - start).count();
}

inline void compact(std::vector<TripBased::Shortcut>& shortcuts) {
    std::sort(shortcuts.begin(), shortcuts.end(), [](const TripBased::Shortcut& a, const TripBased::Shortcut& b) {
        return std::make_pair(a.origin, a.destination) < std::make_pair(b.origin, b.destination);
    });
    shortcuts.erase(std::unique(shortcuts.begin(), shortcuts.end(), [](const TripBased::Shortcut& a, const TripBased::Shortcut& b) {
        return a.origin == b.origin && a.destination == b.destination;
    }), shortcuts.end());
}

int main(int argc, char** argv) {
    if (argc < 6) { std::cout << "Usage: BuildEventFILTRA <raptor input> <trip-based output|-> <radius> <threads> <filtra|filtra-ties|filtra-ties-shortwalk|original> [sampleEvery]" << std::endl; return 1; }
    const int radius = std::stoi(argv[3]);
    const int threads = std::stoi(argv[4]);
    const std::string mode = argv[5];
    const size_t sampleEvery = (argc > 6) ? std::stoul(argv[6]) : 1;

    RAPTOR::Data raptor(argv[1]);
    raptor.useImplicitDepartureBufferTimes();
    {
        DynamicTransferGraph graph;
        graph.addVertices(raptor.transferGraph.numVertices());
        size_t dropped = 0;
        for (const Vertex from : raptor.transferGraph.vertices()) {
            graph.set(Coordinates, from, raptor.transferGraph.get(Coordinates, from));
            for (const Edge edge : raptor.transferGraph.edgesFrom(from)) {
                const int travelTime = raptor.transferGraph.get(TravelTime, edge);
                if (travelTime > radius) { dropped++; continue; }
                graph.addEdge(from, raptor.transferGraph.get(ToVertex, edge)).set(TravelTime, travelTime);
            }
        }
        Graph::move(std::move(graph), raptor.transferGraph);
        std::cout << "footpath edges: " << raptor.transferGraph.numEdges() << "  (removed above radius: " << dropped << ")" << std::endl;
    }
    raptor.sortTransferGraphEdgesByTravelTime();
    TripBased::Data data(raptor);
    std::cout << "stops: " << data.numberOfStops() << "  trips: " << data.numberOfTrips() << "  stop events: " << data.numberOfStopEvents() << std::endl;

    const Clock::time_point start = Clock::now();
    std::vector<TripBased::Shortcut> shortcuts;
    std::mutex mutex;
    std::atomic<size_t> next(0);
    std::vector<std::thread> pool;

    if (mode == "filtra") {
        const size_t n = data.numberOfStops();
        std::atomic<size_t> departures(0);
        for (int t = 0; t < threads; t++) {
            pool.emplace_back([&]() {
                TripBased::FILTRAShortcutSearch search(data.raptorData, radius);
                std::vector<TripBased::Shortcut> local;
                size_t compactedSize = 0;
                while (true) {
                    const size_t i = next.fetch_add(1);
                    if (i >= n) break;
                    if (i % sampleEvery != 0) continue;
                    search.run(StopId(i), local);
                    if (local.size() > 2 * compactedSize + 4000000) {
                        compact(local);
                        compactedSize = local.size();
                    }
                    if (i % 1000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  stop " << i << "/" << n << "  " << seconds(start) << "s" << std::endl; }
                }
                compact(local);
                departures += search.getNumberOfDepartures();
                std::lock_guard<std::mutex> lock(mutex);
                shortcuts.insert(shortcuts.end(), local.begin(), local.end());
            });
        }
        for (std::thread& thread : pool) thread.join();
        std::cout << "departures: " << departures << std::endl;
    } else if (mode == "filtra-ties" || mode == "filtra-ties-shortwalk") {
        const size_t n = data.numberOfStops();
        std::atomic<size_t> departures(0);
        for (int t = 0; t < threads; t++) {
            pool.emplace_back([&]() {
                TripBased::FILTRATieKeepingShortcutSearch search(data.raptorData, radius, mode == "filtra-ties-shortwalk");
                std::vector<TripBased::Shortcut> local;
                size_t compactedSize = 0;
                while (true) {
                    const size_t i = next.fetch_add(1);
                    if (i >= n) break;
                    if (i % sampleEvery != 0) continue;
                    search.run(StopId(i), local);
                    if (local.size() > 2 * compactedSize + 4000000) {
                        compact(local);
                        compactedSize = local.size();
                    }
                    if (i % 1000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  stop " << i << "/" << n << "  " << seconds(start) << "s" << std::endl; }
                }
                compact(local);
                departures += search.getNumberOfDepartures();
                std::lock_guard<std::mutex> lock(mutex);
                shortcuts.insert(shortcuts.end(), local.begin(), local.end());
            });
        }
        for (std::thread& thread : pool) thread.join();
        std::cout << "departures: " << departures << std::endl;
    } else {
        pool.clear();
        const size_t n = data.numberOfTrips();
        for (int t = 0; t < threads; t++) {
            pool.emplace_back([&]() {
                TripBased::StopEventGraphBuilder builder(data);
                while (true) {
                    const size_t i = next.fetch_add(1);
                    if (i >= n) break;
                    if (i % sampleEvery != 0) continue;
                    builder.generateFullTransfers(TripId(i));
                    builder.reduceTransfers(TripId(i));
                    if (i % 20000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  trip " << i << "/" << n << "  " << seconds(start) << "s" << std::endl; }
                }
                std::lock_guard<std::mutex> lock(mutex);
                for (const auto [edge, from] : builder.getStopEventGraph().edgesWithFromVertex()) {
                    shortcuts.emplace_back(StopEventId(from), StopEventId(builder.getStopEventGraph().get(ToVertex, edge)), 0);
                }
            });
        }
        for (std::thread& thread : pool) thread.join();
    }
    compact(shortcuts);
    if (mode != "original") {
        // Between the same two trips, a transfer (i -> j) is redundant if another transfer (i' -> j') exists
        // with i' >= i (leave the first trip no earlier) and j' <= j (enter the second trip no later).
        const size_t before = shortcuts.size();
        std::sort(shortcuts.begin(), shortcuts.end(), [&](const TripBased::Shortcut& a, const TripBased::Shortcut& b) {
            const TripId fromA = data.tripOfStopEvent[a.origin], fromB = data.tripOfStopEvent[b.origin];
            if (fromA != fromB) return fromA < fromB;
            const TripId toA = data.tripOfStopEvent[a.destination], toB = data.tripOfStopEvent[b.destination];
            if (toA != toB) return toA < toB;
            if (a.origin != b.origin) return a.origin > b.origin;
            return a.destination < b.destination;
        });
        std::vector<TripBased::Shortcut> kept;
        TripId fromTrip = noTripId, toTrip = noTripId;
        StopEventId minDestination = noStopEvent;
        for (const TripBased::Shortcut& shortcut : shortcuts) {
            const TripId a = data.tripOfStopEvent[shortcut.origin], b = data.tripOfStopEvent[shortcut.destination];
            if (a != fromTrip || b != toTrip) { fromTrip = a; toTrip = b; minDestination = noStopEvent; }
            if (shortcut.destination >= minDestination) continue;
            minDestination = shortcut.destination;
            kept.emplace_back(shortcut);
        }
        shortcuts.swap(kept);
        compact(shortcuts);
        std::cout << "transfers before removing redundant ones between the same two trips: " << before << std::endl;
    }
    std::cout << "mode: " << mode << "  transfers: " << shortcuts.size() << "  build time: " << seconds(start) << "s" << std::endl;

    TransferEdgeList stopEventGraph;
    stopEventGraph.addVertices(data.numberOfStopEvents());
    for (const TripBased::Shortcut& shortcut : shortcuts) {
        stopEventGraph.addEdge(Vertex(shortcut.origin), Vertex(shortcut.destination)).set(TravelTime, shortcut.walkingDistance);
    }
    Graph::move(std::move(stopEventGraph), data.stopEventGraph);
    data.stopEventGraph.sortEdges(ToVertex);
    data.printInfo();
    if (std::string(argv[2]) != "-") data.serialize(argv[2]);
    return 0;
}
