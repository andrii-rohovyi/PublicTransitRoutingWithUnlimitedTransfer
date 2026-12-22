#include <chrono>
#include <iostream>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/RAPTOR/Entities/ArrivalLabel.h"
#include "DataStructures/TripBased/Data.h"
#include "DataStructures/Queries/Queries.h"
#include "Algorithms/RAPTOR/RAPTOR.h"
#include "Algorithms/TripBased/Query/TransitiveQuery.h"

// Evaluates Trip-Based Routing on event-to-event transfers against one-hop RAPTOR.
// Usage: EvalEventFILTRA <trip-based data> <numQueries> [--dump]
// Both algorithms use the footpath graph stored in the Trip-Based data
// (one footpath edge between two trips, before the first and after the last trip).
int main(int argc, char** argv) {
    if (argc < 3) { std::cout << "Usage: EvalEventFILTRA <trip-based data> <numQueries> [--dump]" << std::endl; return 1; }
    TripBased::Data data(argv[1]);
    data.printInfo();
    const size_t n = std::stoul(argv[2]);
    const bool dump = (argc > 3);

    RAPTOR::RAPTOR<true, RAPTOR::NoProfiler, false> raptor(data.raptorData);
    TripBased::TransitiveQuery<TripBased::AggregateProfiler> tripBased(data);

    const std::vector<StopQuery> queries = generateRandomStopQueries(data.numberOfStops(), n);
    using Clock = std::chrono::steady_clock;
    double tRaptor = 0, tTripBased = 0;
    size_t ok = 0, bad = 0;
    for (const StopQuery& q : queries) {
        auto t = Clock::now();
        raptor.run(q.source, q.departureTime, q.target);
        tRaptor += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        tripBased.run(q.source, q.departureTime, q.target);
        tTripBased += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        const auto a = raptor.getArrivals();
        const auto b = tripBased.getArrivals();
        if (a == b) { ok++; continue; }
        bad++;
        if (dump && bad <= 3) {
            std::cout << "MISMATCH " << q.source << "->" << q.target << " @" << q.departureTime << "\n  raptor    :";
            for (const auto& l : a) std::cout << " (" << l.arrivalTime << "," << l.numberOfTrips << ")";
            std::cout << "\n  trip-based:";
            for (const auto& l : b) std::cout << " (" << l.arrivalTime << "," << l.numberOfTrips << ")";
            std::cout << std::endl;
        }
    }
    std::cout << "identical " << ok << "/" << n << "  mismatches " << bad << std::endl;
    std::cout << "avg query time [ms]: one-hop RAPTOR " << tRaptor / n << "  Trip-Based " << tTripBased / n << "  speedup " << tRaptor / tTripBased << std::endl;
    tripBased.getProfiler().printStatistics();
    return 0;
}
