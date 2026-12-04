#include <algorithm>
#include <chrono>
#include <iostream>
#include <tuple>
#include <vector>
#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/RAPTOR/Entities/ArrivalLabel.h"
#include "DataStructures/Queries/Queries.h"
#include "DataStructures/Graph/Graph.h"
#include "Algorithms/RAPTOR/McRAPTOR.h"
#include "Algorithms/RAPTOR/FILTRA/OneHopMcRAPTOR.h"
// Three-criteria (arrival time, walking time, trips) evaluation of FILTRA shortcuts.
// Usage: EvalMcFILTRA <shortcuts> <input> <numQueries> <radius> [--dump]
// Compares three one-hop algorithms on random stop-to-stop queries:
//   reference: McRAPTOR<true, false> from the repository on the input graph
//   base:      OneHopMcRAPTOR on the input graph
//   filtra:    OneHopMcRAPTOR with shortcuts for intermediate transfers
using Triple = std::tuple<int, int, int>;

inline std::vector<Triple> normalize(const std::vector<RAPTOR::WalkingParetoLabel>& labels) {
    std::vector<Triple> result;
    for (const RAPTOR::WalkingParetoLabel& label : labels) result.emplace_back(label.numberOfTrips, label.arrivalTime, label.walkingDistance);
    std::sort(result.begin(), result.end());
    result.erase(std::unique(result.begin(), result.end()), result.end());
    return result;
}

inline void print(const char* name, const std::vector<Triple>& labels) {
    std::cout << "  " << name << ":";
    for (const Triple& l : labels) std::cout << " (" << std::get<1>(l) << "," << std::get<2>(l) << "," << std::get<0>(l) << ")";
    std::cout << std::endl;
}

int main(int argc, char** argv) {
    if (argc < 5) { std::cout << "Usage: EvalMcFILTRA <shortcuts> <input> <numQueries> <radius> [--dump]" << std::endl; return 1; }
    RAPTOR::Data sc = RAPTOR::Data::FromBinary(argv[1]);
    sc.useImplicitDepartureBufferTimes(); sc.sortTransferGraphEdgesByTravelTime();
    RAPTOR::Data in = RAPTOR::Data::FromBinary(argv[2]);
    in.useImplicitDepartureBufferTimes(); in.sortTransferGraphEdgesByTravelTime();
    const size_t n = std::stoul(argv[3]);
    const int radius = std::stoi(argv[4]);
    const bool dump = (argc > 5);

    //The repository McRAPTOR has no radius parameter: give it the input graph without the edges above the radius.
    RAPTOR::Data ref = in;
    {
        DynamicTransferGraph graph;
        graph.addVertices(in.transferGraph.numVertices());
        size_t dropped = 0;
        for (const Vertex from : in.transferGraph.vertices()) {
            graph.set(Coordinates, from, in.transferGraph.get(Coordinates, from));
            for (const Edge edge : in.transferGraph.edgesFrom(from)) {
                const int travelTime = in.transferGraph.get(TravelTime, edge);
                if (travelTime > radius) { dropped++; continue; }
                graph.addEdge(from, in.transferGraph.get(ToVertex, edge)).set(TravelTime, travelTime);
            }
        }
        Graph::move(std::move(graph), ref.transferGraph);
        std::cout << "input edges: " << in.transferGraph.numEdges() << "  above radius (ignored): " << dropped
                  << "  shortcut edges: " << sc.transferGraph.numEdges() << std::endl;
    }

    RAPTOR::McRAPTOR<true, false> reference(ref);
    RAPTOR::FILTRA::OneHopMcRAPTOR base(in, in.transferGraph, radius);
    RAPTOR::FILTRA::OneHopMcRAPTOR filtra(in, sc.transferGraph, radius);

    const std::vector<StopQuery> queries = generateRandomStopQueries(in.numberOfStops(), n);
    using Clock = std::chrono::steady_clock;
    double tRef = 0, tBase = 0, tFiltra = 0;
    size_t ok = 0, badBase = 0, badFiltra = 0, labels = 0;
    for (const StopQuery& q : queries) {
        auto t = Clock::now();
        reference.run(q.source, q.departureTime, q.target);
        tRef += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        base.run(q.source, q.departureTime, q.target);
        tBase += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        t = Clock::now();
        filtra.run(q.source, q.departureTime, q.target);
        tFiltra += std::chrono::duration<double, std::milli>(Clock::now() - t).count();
        const std::vector<Triple> a = normalize(reference.getResults());
        const std::vector<Triple> b = normalize(base.getResults());
        const std::vector<Triple> c = normalize(filtra.getResults());
        labels += a.size();
        if (a != b) badBase++;
        if (a != c) badFiltra++;
        if (a == b && a == c) { ok++; continue; }
        if (dump && (badBase + badFiltra) <= 6) {
            std::cout << "MISMATCH " << q.source << "->" << q.target << " @" << q.departureTime << "  (arrival,walking,trips)" << std::endl;
            print("reference", a);
            if (a != b) print("base     ", b);
            if (a != c) print("filtra   ", c);
        }
    }
    std::cout << "radius " << radius << "s: identical " << ok << "/" << n << "  base mismatches " << badBase << "  filtra mismatches " << badFiltra
              << "  avg Pareto labels " << double(labels) / n << std::endl;
    std::cout << "avg query time [ms]: reference McRAPTOR " << tRef / n << "  base " << tBase / n << "  filtra " << tFiltra / n
              << "  speedup (base/filtra) " << tBase / tFiltra << std::endl;
    std::cout << "avg relaxed edges: base " << double(base.getNumberOfRelaxedEdges()) / n << "  filtra " << double(filtra.getNumberOfRelaxedEdges()) / n << std::endl;
    return 0;
}
