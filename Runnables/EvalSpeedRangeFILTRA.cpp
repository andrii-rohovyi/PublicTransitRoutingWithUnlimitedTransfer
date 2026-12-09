#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/RAPTOR/Entities/ArrivalLabel.h"
#include "DataStructures/Queries/Queries.h"
#include "DataStructures/Graph/Graph.h"
#include "Helpers/IO/Serialization.h"
#include "Algorithms/RAPTOR/RAPTOR.h"
#include "Algorithms/RAPTOR/ULTRARAPTOR.h"
#include "Algorithms/RAPTOR/InitialTransfers.h"

// Evaluates speed-annotated FILTRA shortcuts (output of BuildSpeedRangeFILTRA).
// Usage: EvalSpeedRangeFILTRA <distance graph> <speed ranges> <numQueries> <speed> [<speed> ...]   (km/h)
// For each query speed v, one-hop RAPTOR on the full graph is compared with one-hop RAPTOR that uses only
// the edges with vMin <= v <= vMax for intermediate transfers. Travel times are ceil(distance / v).
inline int travelTime(const int distance, const double speedInKMH) noexcept {
    return int(std::ceil(distance * 3.6 / speedInKMH - 1e-9));
}

int main(int argc, char** argv) {
    if (argc < 5) { std::cout << "Usage: EvalSpeedRangeFILTRA <distance graph> <speed ranges> <numQueries> <speed> [<speed> ...]" << std::endl; return 1; }
    RAPTOR::Data base = RAPTOR::Data::FromBinary(argv[1]);
    base.useImplicitDepartureBufferTimes();
    std::vector<double> range;
    std::vector<float> minSpeed, maxSpeed;
    std::vector<uint64_t> bins;
    IO::deserialize(argv[2], range, minSpeed, maxSpeed, bins);
    const size_t n = std::stoul(argv[3]);
    const std::vector<StopQuery> queries = generateRandomStopQueries(base.numberOfStops(), n);

    for (int a = 4; a < argc; a++) {
        const double speed = std::stod(argv[a]);
        const int bin = std::min(63, std::max(0, int(64 * std::log(speed / range[0]) / std::log(range[1] / range[0]))));
        DynamicTransferGraph full, interval;
        for (DynamicTransferGraph* graph : {&full, &interval}) {
            graph->addVertices(base.transferGraph.numVertices());
            for (const Vertex v : base.transferGraph.vertices()) graph->set(Coordinates, v, base.transferGraph.get(Coordinates, v));
        }
        size_t binEdges = 0;
        for (const Vertex from : base.transferGraph.vertices()) {
            for (const Edge edge : base.transferGraph.edgesFrom(from)) {
                const Vertex to = base.transferGraph.get(ToVertex, edge);
                const int time = travelTime(base.transferGraph.get(TravelTime, edge), speed);
                full.addEdge(from, to).set(TravelTime, time);
                if (bins[edge] == 0) continue;
                if (minSpeed[edge] * 0.999999 <= speed && speed <= maxSpeed[edge] * 1.000001) interval.addEdge(from, to).set(TravelTime, time);
                if (bins[edge] & (uint64_t(1) << bin)) binEdges++;
            }
        }
        RAPTOR::Data in = base;
        Graph::move(std::move(full), in.transferGraph);
        in.sortTransferGraphEdgesByTravelTime();
        RAPTOR::Data sc = base;
        Graph::move(std::move(interval), sc.transferGraph);
        sc.sortTransferGraphEdgesByTravelTime();

        RAPTOR::RAPTOR<true, RAPTOR::AggregateProfiler, false> reference(in);
        RAPTOR::ULTRARAPTOR<RAPTOR::AggregateProfiler, false, RAPTOR::TransitiveInitialTransfers, true> filtra(sc, in.transferGraph, in.transferGraph);
        using Clock = std::chrono::steady_clock;
        double tReference = 0, tFiltra = 0;
        size_t ok = 0, bad = 0;
        for (const StopQuery& q : queries) {
            auto t = Clock::now();
            reference.run(q.source, q.departureTime, q.target, INFTY, INFTY);
            tReference += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
            t = Clock::now();
            filtra.run(Vertex(q.source), q.departureTime, Vertex(q.target), INFTY, INFTY);
            tFiltra += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
            const auto x = reference.getArrivals();
            const auto y = filtra.getArrivals();
            if (x == y) { ok++; continue; }
            bad++;
            if (bad <= 2) {
                std::cout << "MISMATCH " << q.source << "->" << q.target << " @" << q.departureTime << "\n  reference:";
                for (const auto& l : x) std::cout << " (" << l.arrivalTime << "," << l.numberOfTrips << ")";
                std::cout << "\n  filtra   :";
                for (const auto& l : y) std::cout << " (" << l.arrivalTime << "," << l.numberOfTrips << ")";
                std::cout << std::endl;
            }
        }
        std::cout << "speed " << speed << " km/h: input edges " << in.transferGraph.numEdges() << "  edges with v in [vMin, vMax]: " << sc.transferGraph.numEdges()
                  << "  (edges whose speed bin is marked: " << binEdges << ")  identical " << ok << "/" << n << "  mismatches " << bad
                  << "  query [ms] " << tReference / n << " -> " << tFiltra / n << "  speedup " << tReference / tFiltra << std::endl;
    }
    return 0;
}
