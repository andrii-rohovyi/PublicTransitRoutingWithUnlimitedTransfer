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

// Evaluates speed-annotated FILTRA shortcuts (output of BuildSpeedIntervalFILTRA in cells mode).
// Usage: EvalSpeedIntervalFILTRA <distance graph> <intervals> <numQueries> <speed> [<speed> ...]   (km/h)
// Every edge gets one interval [v_min, v_max]: from the lowest to the highest speed cell in which it is needed.
// For each query speed v, one-hop RAPTOR on the full graph is compared with one-hop RAPTOR that uses only
// the edges with v_min <= v <= v_max for intermediate transfers. Travel times are ceil(distance / v).
inline int travelTime(const int distance, const double speedInKMH) noexcept {
    return int(std::ceil(distance * 3.6 / speedInKMH - 1e-9));
}

int main(int argc, char** argv) {
    if (argc < 5) { std::cout << "Usage: EvalSpeedIntervalFILTRA <distance graph> <intervals> <numQueries> <speed> [<speed> ...]" << std::endl; return 1; }
    RAPTOR::Data base = RAPTOR::Data::FromBinary(argv[1]);
    base.useImplicitDepartureBufferTimes();
    std::vector<double> speeds;
    std::vector<uint32_t> masks;
    IO::deserialize(argv[2], speeds, masks);
    const size_t n = std::stoul(argv[3]);
    const size_t numberOfCells = speeds.size() - 1;
    const std::vector<StopQuery> queries = generateRandomStopQueries(base.numberOfStops(), n);

    for (int a = 4; a < argc; a++) {
        const double speed = std::stod(argv[a]);
        DynamicTransferGraph full, interval, cells;
        for (DynamicTransferGraph* graph : {&full, &interval, &cells}) {
            graph->addVertices(base.transferGraph.numVertices());
            for (const Vertex v : base.transferGraph.vertices()) graph->set(Coordinates, v, base.transferGraph.get(Coordinates, v));
        }
        for (const Vertex from : base.transferGraph.vertices()) {
            for (const Edge edge : base.transferGraph.edgesFrom(from)) {
                const Vertex to = base.transferGraph.get(ToVertex, edge);
                const int time = travelTime(base.transferGraph.get(TravelTime, edge), speed);
                full.addEdge(from, to).set(TravelTime, time);
                const uint32_t mask = masks[edge];
                if (mask == 0) continue;
                size_t first = 0, last = 0;
                bool inCell = false;
                for (size_t c = 0; c < numberOfCells; c++) {
                    if (!(mask & (1u << c))) continue;
                    if (mask == (mask & (~0u << c))) first = c;
                    last = c;
                    if (speeds[c] <= speed && speed <= speeds[c + 1]) inCell = true;
                }
                if (speeds[first] <= speed && speed <= speeds[last + 1]) interval.addEdge(from, to).set(TravelTime, time);
                if (inCell) cells.addEdge(from, to).set(TravelTime, time);
            }
        }
        const size_t cellEdges = cells.numEdges();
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
        std::cout << "speed " << speed << " km/h: input edges " << in.transferGraph.numEdges() << "  interval edges " << sc.transferGraph.numEdges()
                  << "  (edges of the cell alone: " << cellEdges << ")  identical " << ok << "/" << n << "  mismatches " << bad
                  << "  query [ms] " << tReference / n << " -> " << tFiltra / n << "  speedup " << tReference / tFiltra << std::endl;
    }
    return 0;
}
