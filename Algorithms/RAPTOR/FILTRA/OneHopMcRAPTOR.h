#pragma once

#include <vector>

#include "../../../DataStructures/Container/IndexedSet.h"
#include "../../../DataStructures/Container/Map.h"
#include "../../../DataStructures/RAPTOR/Data.h"
#include "../../../DataStructures/RAPTOR/Entities/ArrivalLabel.h"
#include "../../../DataStructures/RAPTOR/Entities/Bags.h"

namespace RAPTOR::FILTRA {

// One-hop McRAPTOR (arrival time, walking time, number of trips) with separate
// footpath graphs for intermediate transfers and for initial/final transfers.
//
//   initial/final transfers: one edge of data.transferGraph (<= radius)
//   intermediate transfers:  one edge of intermediateGraph  (<= radius)
//
// With intermediateGraph == data.transferGraph this is plain one-hop McRAPTOR
// (same results as McRAPTOR<true, false>). With a FILTRA shortcut graph it is
// the FILTRA query. Both graphs must have their edges sorted by travel time,
// and data.transferGraph must be symmetric.
class OneHopMcRAPTOR {

private:
    struct Label {
        Label(const int arrivalTime = never, const int walkingDistance = INFTY) :
            arrivalTime(arrivalTime),
            walkingDistance(walkingDistance) {
        }

        template<typename OTHER>
        inline bool dominates(const OTHER& other) const noexcept {
            return arrivalTime <= other.arrivalTime && walkingDistance <= other.walkingDistance;
        }

        int arrivalTime;
        int walkingDistance;
    };

    struct RouteLabel {
        const StopEvent* trip;
        int walkingDistance;

        inline bool dominates(const RouteLabel& other) const noexcept {
            return trip <= other.trip && walkingDistance <= other.walkingDistance;
        }
    };

    struct BestBag {
        Bag<Label> byRoute;
        Bag<Label> byTransfer;
    };

    using BagType = Bag<Label>;
    using Round = std::vector<BagType>;

public:
    OneHopMcRAPTOR(const Data& data, const TransferGraph& intermediateGraph, const int maxTransferTravelTime) :
        data(data),
        intermediateGraph(intermediateGraph),
        maxTransferTravelTime(maxTransferTravelTime),
        bestLabels(data.numberOfStops()),
        targetDistance(data.numberOfStops(), INFTY),
        stopsUpdatedByRoute(data.numberOfStops()),
        stopsUpdatedByTransfer(data.numberOfStops()),
        routesServingUpdatedStops(data.numberOfRoutes()),
        sourceStop(noStop),
        targetStop(noStop) {
        Assert(data.hasImplicitBufferTimes(), "Departure buffer times have to be implicit!");
    }

    inline void run(const StopId source, const int departureTime, const StopId target) noexcept {
        clear();
        sourceStop = source;
        targetStop = target;
        for (const Edge edge : data.transferGraph.edgesFrom(target)) {
            const int travelTime = data.transferGraph.get(TravelTime, edge);
            if (travelTime > maxTransferTravelTime) break;
            targetDistance[data.transferGraph.get(ToVertex, edge)] = travelTime;
        }

        startNewRound();
        arrivalByRoute(source, Label(departureTime, 0));
        startNewRound();
        relaxTransfers<true>();

        while (true) {
            startNewRound();
            collectRoutesServingUpdatedStops();
            scanRoutes();
            if (stopsUpdatedByRoute.empty()) break;
            startNewRound();
            relaxTransfers<false>();
        }
    }

    inline std::vector<WalkingParetoLabel> getResults() const noexcept {
        std::vector<WalkingParetoLabel> result;
        for (size_t round = 0; round < rounds.size(); round += 2) {
            const size_t trueRound = std::min(round + 1, rounds.size() - 1);
            for (const Label& label : rounds[trueRound][targetStop].labels) {
                result.emplace_back(label, round / 2);
            }
        }
        return result;
    }

    inline size_t getNumberOfRelaxedEdges() const noexcept {return relaxedEdges;}
    inline size_t getNumberOfScannedRoutes() const noexcept {return scannedRoutes;}

private:
    inline void clear() noexcept {
        if (targetStop != noStop) {
            for (const Edge edge : data.transferGraph.edgesFrom(targetStop)) {
                targetDistance[data.transferGraph.get(ToVertex, edge)] = INFTY;
            }
        }
        stopsUpdatedByRoute.clear();
        stopsUpdatedByTransfer.clear();
        routesServingUpdatedStops.clear();
        rounds.clear();
        Vector::fill(bestLabels);
    }

    inline void collectRoutesServingUpdatedStops() noexcept {
        for (const StopId stop : stopsUpdatedByTransfer) {
            for (const RouteSegment& route : data.routesContainingStop(stop)) {
                if (route.stopIndex + 1 == data.numberOfStopsInRoute(route.routeId)) continue;
                if (routesServingUpdatedStops.contains(route.routeId)) {
                    routesServingUpdatedStops[route.routeId] = std::min(routesServingUpdatedStops[route.routeId], route.stopIndex);
                } else {
                    routesServingUpdatedStops.insert(route.routeId, route.stopIndex);
                }
            }
        }
    }

    inline void scanRoutes() noexcept {
        stopsUpdatedByRoute.clear();
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            scannedRoutes++;
            StopIndex stopIndex = routesServingUpdatedStops[route];
            const size_t tripSize = data.numberOfStopsInRoute(route);
            const StopId* stops = data.stopArrayOfRoute(route);
            StopId stop = stops[stopIndex];
            const StopEvent* firstTrip = data.firstTripOfRoute(route);
            const StopEvent* lastTrip = data.lastTripOfRoute(route);
            RouteBag<RouteLabel> routeBag;
            while (stopIndex < tripSize - 1) {
                for (const Label& label : previousRound()[stop].labels) {
                    const StopEvent* trip = firstTrip;
                    while ((trip < lastTrip) && (trip[stopIndex].departureTime < label.arrivalTime)) {
                        trip += tripSize;
                    }
                    if (trip[stopIndex].departureTime < label.arrivalTime) continue;
                    routeBag.merge(RouteLabel{trip, label.walkingDistance});
                }
                stopIndex++;
                stop = stops[stopIndex];
                for (const RouteLabel& label : routeBag.labels) {
                    arrivalByRoute(stop, Label(label.trip[stopIndex].arrivalTime, label.walkingDistance));
                }
            }
        }
    }

    template<bool INITIAL>
    inline void relaxTransfers() noexcept {
        stopsUpdatedByTransfer.clear();
        routesServingUpdatedStops.clear();
        for (const StopId stop : stopsUpdatedByRoute) {
            stopsUpdatedByTransfer.insert(stop);
            currentRound()[stop] = previousRound()[stop];
        }
        const TransferGraph& graph = INITIAL ? data.transferGraph : intermediateGraph;
        for (const StopId stop : stopsUpdatedByRoute) {
            const BagType& bag = previousRound()[stop];
            for (const Edge edge : graph.edgesFrom(stop)) {
                const int travelTime = graph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                relaxedEdges++;
                const StopId toStop = StopId(graph.get(ToVertex, edge));
                for (const Label& label : bag.labels) {
                    arrivalByTransfer(toStop, Label(label.arrivalTime + travelTime, label.walkingDistance + travelTime));
                }
            }
            if constexpr (!INITIAL) {
                //Final transfer: one edge of the full graph into the target.
                const int travelTime = targetDistance[stop];
                if (travelTime == INFTY) continue;
                relaxedEdges++;
                for (const Label& label : bag.labels) {
                    arrivalByTransfer(targetStop, Label(label.arrivalTime + travelTime, label.walkingDistance + travelTime));
                }
            }
        }
    }

    inline Round& currentRound() noexcept {return rounds.back();}
    inline Round& previousRound() noexcept {return rounds[rounds.size() - 2];}

    inline void startNewRound() noexcept {
        rounds.emplace_back(data.numberOfStops());
    }

    inline void arrivalByTransfer(const StopId stop, const Label& label) noexcept {
        if (bestLabels[targetStop].byTransfer.dominates(label)) return;
        if (!bestLabels[stop].byTransfer.merge(label)) return;
        currentRound()[stop].mergeUndominated(label);
        stopsUpdatedByTransfer.insert(stop);
    }

    inline void arrivalByRoute(const StopId stop, const Label& label) noexcept {
        if (bestLabels[targetStop].byTransfer.dominates(label)) return;
        if (!bestLabels[stop].byRoute.merge(label)) return;
        bestLabels[stop].byTransfer.merge(label);
        currentRound()[stop].mergeUndominated(label);
        stopsUpdatedByRoute.insert(stop);
    }

private:
    const Data& data;
    const TransferGraph& intermediateGraph;
    const int maxTransferTravelTime;

    std::vector<Round> rounds;
    std::vector<BestBag> bestLabels;
    std::vector<int> targetDistance;

    IndexedSet<false, StopId> stopsUpdatedByRoute;
    IndexedSet<false, StopId> stopsUpdatedByTransfer;
    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;

    StopId sourceStop;
    StopId targetStop;

    size_t relaxedEdges = 0;
    size_t scannedRoutes = 0;
};

}
