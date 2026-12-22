#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "Helpers/IO/Serialization.h"
#include "Algorithms/RAPTOR/FILTRA/SpeedParetoShortcutSearch.h"

// FILTRA shortcuts annotated with the range of transfer speeds [vMin, vMax] for which they may be required.
// The transfer speed is treated as a second criterion (see SpeedParetoShortcutSearch): candidates and witnesses are
// compared at the same speed wherever this can be done exactly.
// Usage: BuildSpeedParetoFILTRA <distance graph> <output|-> <threads> <sampleEvery> <lowSpeed> <highSpeed> [<witness speed> ...]   (km/h)
//
// The input is a one-hop RAPTOR network whose footpath travel times are distances in metres
// (BuildOneHopGraph with speed 3.6). The travel time of an edge at speed v is ceil(distance / v).
// One search covers the whole speed range. The optional witness speeds (between lowSpeed and highSpeed)
// only make the pruning stronger: witnesses are evaluated at lowSpeed and at each of these speeds.
int main(int argc, char** argv) {
    if (argc < 7) { std::cout << "Usage: BuildSpeedParetoFILTRA <distance graph> <output|-> <threads> <sampleEvery> <lowSpeed> <highSpeed> [<witness speed> ...]" << std::endl; return 1; }
    RAPTOR::Data data(argv[1]);
    data.useImplicitDepartureBufferTimes();
    const int threads = std::stoi(argv[3]);
    const size_t sampleEvery = std::stoul(argv[4]);
    const double highSpeed = std::stod(argv[6]);
    std::vector<double> gridSpeeds(1, std::stod(argv[5]));
    for (int i = 7; i < argc; i++) gridSpeeds.emplace_back(std::stod(argv[i]));

    using Search = RAPTOR::FILTRA::SpeedParetoShortcutSearch;
    const Search::SharedData shared(data, gridSpeeds, highSpeed);
    const Search::ReverseGraph reverse(data);
    const size_t numEdges = data.transferGraph.numEdges();
    std::cout << "stops: " << data.numberOfStops() << "  footpath edges: " << numEdges << "  speed range: [" << gridSpeeds.front() << ", " << highSpeed
              << "] km/h  witness speeds: " << gridSpeeds.size() << std::endl;

    const auto start = std::chrono::steady_clock::now();
    Search::Result result(numEdges);
    std::atomic<size_t> next(0), departures(0), candidates(0), exactSurvivors(0), openCandidates(0), gridSurvivors(0);
    std::mutex mutex;
    std::vector<std::thread> pool;
    const size_t n = data.numberOfStops();
    for (int t = 0; t < threads; t++) {
        pool.emplace_back([&]() {
            Search::Result local(numEdges);
            Search search(data, shared, reverse, local);
            while (true) {
                const size_t i = next.fetch_add(1);
                if (i >= n) break;
                if (i % sampleEvery != 0) continue;
                search.run(StopId(i));
                if (i % 2000 == 0) { std::lock_guard<std::mutex> lock(mutex); std::cout << "  stop " << i << "/" << n << "  " << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << "s" << std::endl; }
            }
            departures += search.getNumberOfDepartures();
            candidates += search.getNumberOfCandidates();
            exactSurvivors += search.getNumberOfExactSurvivors();
            openCandidates += search.getNumberOfOpenCandidates();
            gridSurvivors += search.getNumberOfGridSurvivors();
            std::lock_guard<std::mutex> lock(mutex);
            result.merge(local);
        });
    }
    for (std::thread& thread : pool) thread.join();
    std::cout << "departures: " << departures << "  candidates: " << candidates << "  kept by exact end states: " << exactSurvivors
              << "  left open: " << openCandidates << "  kept pieces by grid end states: " << gridSurvivors
              << "  build time: " << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << "s" << std::endl;

    //Statistics. The speed range is split into 64 logarithmic bins to see whether the speeds of an edge form one interval.
    size_t any = 0, several = 0, coveredBins = 0, hullBins = 0, wholeRange = 0;
    for (size_t e = 0; e < numEdges; e++) {
        const uint64_t mask = result.bins[e];
        if (mask == 0) continue;
        any++;
        const uint64_t hull = shared.binMask(result.minSpeed[e], result.maxSpeed[e]);
        coveredBins += __builtin_popcountll(mask);
        hullBins += __builtin_popcountll(hull);
        if (mask != hull) several++;
        if (hull == ~uint64_t(0)) wholeRange++;
    }
    std::cout << "shortcut edges (required at some speed): " << any << " of " << numEdges << std::endl;
    std::cout << "  speeds form a single interval: " << any - several << "   several intervals: " << several << "  (" << (any ? 100.0 * several / any : 0) << "%)" << std::endl;
    std::cout << "  interval covers the whole speed range: " << wholeRange << std::endl;
    std::cout << "  average share of the speed range per edge: " << (any ? 100.0 * coveredBins / (64.0 * any) : 0) << "%   with one interval per edge: "
              << (any ? 100.0 * hullBins / (64.0 * any) : 0) << "%" << std::endl;
    const std::vector<double> range = {gridSpeeds.front(), highSpeed};
    if (std::string(argv[2]) != "-") IO::serialize(argv[2], range, result.minSpeed, result.maxSpeed, result.bins);
    return 0;
}
