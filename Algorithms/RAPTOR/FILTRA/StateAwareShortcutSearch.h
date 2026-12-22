#pragma once

#include <algorithm>
#include <iostream>
#include <vector>

#include "../../../Helpers/Helpers.h"
#include "../../../Helpers/Vector/Vector.h"

#include "../../../DataStructures/Container/Map.h"
#include "../../../DataStructures/Container/IndexedSet.h"
#include "../../../DataStructures/RAPTOR/Data.h"

namespace RAPTOR::FILTRA {

// State-aware one-hop shortcut search.
//
// In the one-hop query model (RAPTOR<..., TRANSITIVE = false>) a stop has two
// distinct states per round:
//   R(v): reached by a TRIP    -> may board the next trip OR walk one edge
//   T(v): reached by a WALK    -> may ONLY board the next trip (or end there)
// with T(v) <= R(v) (an empty transfer). A walk-arrival therefore must never
// dominate a trip-arrival: the trip-arrival can continue with a walk, the
// walk-arrival cannot (two consecutive transfer edges are forbidden).
//
// The search is run from every stop b and every departure time D of a trip at
// b. The start state is T(b)@D (nothing is assumed about how b was reached), so
// neither candidates nor witnesses may begin with a walk:
//
//   round 1   board any trip at b departing >= D             -> R1
//   transfer  R1(x) + one edge (<= radius), or empty         -> T1 (origin x)
//   round 2   board at T1(y)                                  -> R2
//   final     R2(z) + one edge (<= radius), or empty         -> end state T(w)
//
// A candidate (trip, walk x->y, trip) reaching R2(z) is kept iff there is an
// end state T(w) (w == z or one edge away) where it is not beaten by a witness:
// strictly earlier than every journey with <= 1 trip, and no later than every
// other journey with 2 trips. Ties are resolved in favour of emitting the
// shortcut (superfluous shortcuts are harmless, missing ones are not).
class StateAwareShortcutSearch {

private:
    struct Tied {
        StopId key;
        StopId value;
        int time;
        int edgeTime;
    };

public:
    StateAwareShortcutSearch(const Data& data, DynamicTransferGraph& shortcutGraph, const int maxTransferTravelTime = INFTY) :
        data(data),
        shortcutGraph(shortcutGraph),
        maxTransferTravelTime(maxTransferTravelTime),
        sourceStop(noStop),
        R1(data.numberOfStops(), never),
        T1(data.numberOfStops(), never),
        R2(data.numberOfStops(), never),
        best2(data.numberOfStops(), never),
        origin(data.numberOfStops(), noStop),
        originEdgeTime(data.numberOfStops(), 0),
        routeParent(data.numberOfStops(), noStop),
        emitted(data.numberOfStops(), false),
        isTouched(data.numberOfStops(), false),
        routesServingUpdatedStops(data.numberOfRoutes()),
        stopsReachedByRoute1(data.numberOfStops()),
        stopsToBoard2(data.numberOfStops()),
        stopsReachedByRoute2(data.numberOfStops()) {
        Assert(data.hasImplicitBufferTimes(), "Shortcut search requires implicit departure buffer times!");
    }

    inline void run(const StopId source, const int minTime = -never, const int maxTime = never) noexcept {
        sourceStop = source;
        std::vector<int> departures;
        for (const RouteSegment& segment : data.routesContainingStop(source)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            for (const StopEvent* trip = data.firstTripOfRoute(segment.routeId); trip <= data.lastTripOfRoute(segment.routeId); trip += tripSize) {
                const int departureTime = trip[segment.stopIndex].departureTime;
                if (departureTime < minTime || departureTime > maxTime) continue;
                departures.emplace_back(departureTime);
            }
        }
        std::sort(departures.begin(), departures.end());
        departures.erase(std::unique(departures.begin(), departures.end()), departures.end());
        for (const int departureTime : departures) {
            runForDepartureTime(departureTime);
        }
    }

    inline size_t getNumberOfDepartures() const noexcept {return numberOfDepartures;}

    // Debug: print the fate of one expected shortcut traceOrigin -> traceDest.
    StopId traceOrigin = noStop;
    StopId traceDest = noStop;

private:
    inline void touch(const StopId stop) noexcept {
        if (isTouched[stop]) return;
        isTouched[stop] = true;
        touched.emplace_back(stop);
    }

    inline void reset() noexcept {
        for (const StopId stop : touched) {
            R1[stop] = never;
            T1[stop] = never;
            R2[stop] = never;
            best2[stop] = never;
            origin[stop] = noStop;
            routeParent[stop] = noStop;
            emitted[stop] = false;
            isTouched[stop] = false;
        }
        touched.clear();
        tiedOrigins.clear();
        tiedParents.clear();
        routesServingUpdatedStops.clear();
        stopsReachedByRoute1.clear();
        stopsToBoard2.clear();
        stopsReachedByRoute2.clear();
    }

    inline void runForDepartureTime(const int departureTime) noexcept {
        numberOfDepartures++;
        reset();
        //Start state: T(source) @ departureTime. No initial walk.
        touch(sourceStop);
        T1[sourceStop] = departureTime;

        //Round 1: every trip boardable at the source at or after the departure time.
        collectRoutes(sourceStop, departureTime);
        scanRoutes<1>();

        //Intermediate transfers: one edge from each trip arrival, or the empty transfer.
        for (const StopId stop : stopsReachedByRoute1) {
            if (R1[stop] < T1[stop]) {
                T1[stop] = R1[stop];
                origin[stop] = noStop;
            }
            R2[stop] = R1[stop];
        }
        for (const StopId stop : stopsReachedByRoute1) {
            const int baseTime = R1[stop];
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to) || to == stop) continue;
                const StopId toStop = StopId(to);
                const int arrivalTime = baseTime + travelTime;
                if (arrivalTime < T1[toStop]) {
                    touch(toStop);
                    T1[toStop] = arrivalTime;
                    origin[toStop] = stop;
                    originEdgeTime[toStop] = travelTime;
                    stopsToBoard2.insert(toStop);
                } else if (arrivalTime == T1[toStop] && toStop != sourceStop) {
                    //Tie: keep the transfer as a candidate as well.
                    if (origin[toStop] == noStop) {
                        origin[toStop] = stop;
                        originEdgeTime[toStop] = travelTime;
                        stopsToBoard2.insert(toStop);
                    } else {
                        tiedOrigins.emplace_back(Tied{toStop, stop, arrivalTime, travelTime});
                    }
                }
            }
        }
        //Stops reached by a trip may also board with the empty transfer (witness).
        for (const StopId stop : stopsReachedByRoute1) {
            if (T1[stop] == R1[stop]) stopsToBoard2.insert(stop);
        }

        //Round 2.
        routesServingUpdatedStops.clear();
        for (const StopId stop : stopsToBoard2) {
            collectRoutes(stop, T1[stop]);
        }
        scanRoutes<2>();

        finalPhase();
    }

    inline void collectRoutes(const StopId stop, const int arrivalTime) noexcept {
        for (const RouteSegment& route : data.routesContainingStop(stop)) {
            if (route.stopIndex + 1 == data.numberOfStopsInRoute(route.routeId)) continue;
            if (data.lastTripOfRoute(route.routeId)[route.stopIndex].departureTime < arrivalTime) continue;
            if (routesServingUpdatedStops.contains(route.routeId)) {
                routesServingUpdatedStops[route.routeId] = std::min(routesServingUpdatedStops[route.routeId], route.stopIndex);
            } else {
                routesServingUpdatedStops.insert(route.routeId, route.stopIndex);
            }
        }
    }

    template<int ROUND>
    inline bool canBoard(const StopId stop) const noexcept {
        if constexpr (ROUND == 1) {
            return stop == sourceStop;
        } else {
            return stopsToBoard2.contains(stop);
        }
    }

    template<int ROUND>
    inline void scanRoutes() noexcept {
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            StopIndex stopIndex = routesServingUpdatedStops[route];
            const size_t tripSize = data.numberOfStopsInRoute(route);
            const StopId* stops = data.stopArrayOfRoute(route);
            const StopEvent* firstTrip = data.firstTripOfRoute(route);
            const StopEvent* trip = data.lastTripOfRoute(route);
            StopId stop = stops[stopIndex];
            StopIndex parentIndex = stopIndex;
            bool boarded = false;
            while (stopIndex < tripSize - 1) {
                if (canBoard<ROUND>(stop)) {
                    const int boardTime = T1[stop];
                    if (!boarded) {
                        if (trip[stopIndex].departureTime >= boardTime) {
                            boarded = true;
                            parentIndex = stopIndex;
                            while ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= boardTime)) {
                                trip -= tripSize;
                            }
                        }
                    } else if ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= boardTime)) {
                        do {
                            trip -= tripSize;
                        } while ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= boardTime));
                        parentIndex = stopIndex;
                        pendingTiedBoard.clear();
                    } else if constexpr (ROUND == 2) {
                        //Same trip is also boardable here. Prefer a candidate boarding
                        //stop over a witness one (tie => keep the shortcut).
                        if (trip[stopIndex].departureTime >= boardTime && origin[stop] != noStop && origin[stops[parentIndex]] == noStop) {
                            parentIndex = stopIndex;
                        } else if (trip[stopIndex].departureTime >= boardTime && origin[stop] != noStop) {
                            //Two candidate boarding stops for the same trip: remember both.
                            pendingTiedBoard.emplace_back(stop);
                        }
                    }
                }
                stopIndex++;
                stop = stops[stopIndex];
                if (!boarded) continue;
                const int arrivalTime = trip[stopIndex].arrivalTime;
                const StopId parent = stops[parentIndex];
                if constexpr (ROUND == 1) {
                    if (arrivalTime < R1[stop]) {
                        touch(stop);
                        R1[stop] = arrivalTime;
                        stopsReachedByRoute1.insert(stop);
                    }
                } else {
                    const bool isCandidate = origin[parent] != noStop;
                    if (arrivalTime < R2[stop]) {
                        touch(stop);
                        R2[stop] = arrivalTime;
                        routeParent[stop] = isCandidate ? parent : noStop;
                        stopsReachedByRoute2.insert(stop);
                    } else if (arrivalTime == R2[stop] && arrivalTime < R1[stop]) {
                        //Tie between two 2-trip journeys: keep every candidate.
                        if (isCandidate) {
                            if (routeParent[stop] == noStop) {
                                routeParent[stop] = parent;
                            } else if (routeParent[stop] != parent) {
                                tiedParents.emplace_back(Tied{stop, parent, arrivalTime, 0});
                            }
                        }
                    }
                    if (arrivalTime == R2[stop] && arrivalTime < R1[stop]) {
                        for (const StopId other : pendingTiedBoard) {
                            if (other != routeParent[stop]) tiedParents.emplace_back(Tied{stop, other, arrivalTime, 0});
                        }
                    }
                }
            }
            pendingTiedBoard.clear();
        }
    }

    inline void finalPhase() noexcept {
        if (stopsReachedByRoute2.empty()) return;
        const auto byKey = [](const Tied& a, const Tied& b) {return a.key < b.key;};
        std::sort(tiedOrigins.begin(), tiedOrigins.end(), byKey);
        std::sort(tiedParents.begin(), tiedParents.end(), byKey);
        //Pass 1: best end state T(w) over all journeys with <= 2 trips that end
        //with a trip plus at most one edge.
        const auto relax = [&](const StopId stop) {
            const int baseTime = R2[stop];
            if (baseTime < best2[stop]) best2[stop] = baseTime;
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to)) continue;
                const int arrivalTime = baseTime + travelTime;
                if (arrivalTime < best2[to]) {
                    touch(StopId(to));
                    best2[to] = arrivalTime;
                }
            }
        };
        for (const StopId stop : stopsReachedByRoute2) relax(stop);
        for (const StopId stop : stopsReachedByRoute1) {
            if (!stopsReachedByRoute2.contains(stop)) relax(stop);
        }

        //Pass 2: a candidate survives if it is unbeaten in some end state.
        for (const StopId stop : stopsReachedByRoute2) {
            if (routeParent[stop] == noStop) continue;
            if (allParentsEmitted(stop)) continue;
            if (survives(stop)) emitParents(stop);
        }
    }

    inline std::vector<Tied>::const_iterator firstTied(const std::vector<Tied>& ties, const StopId key) const noexcept {
        return std::lower_bound(ties.begin(), ties.end(), key, [](const Tied& a, const StopId k) {return a.key < k;});
    }

    inline bool allParentsEmitted(const StopId stop) const noexcept {
        if (!emitted[routeParent[stop]]) return false;
        for (auto it = firstTied(tiedParents, stop); it != tiedParents.end() && it->key == stop; ++it) {
            if (it->time == R2[stop] && !emitted[it->value]) return false;
        }
        return true;
    }

    inline bool survives(const StopId stop) const noexcept {
        const int baseTime = R2[stop];
        if (baseTime < T1[stop] && baseTime <= best2[stop]) return true;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const int travelTime = data.transferGraph.get(TravelTime, edge);
            if (travelTime > maxTransferTravelTime) break;
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            const int arrivalTime = baseTime + travelTime;
            if (arrivalTime < T1[to] && arrivalTime <= best2[to]) return true;
        }
        return false;
    }

    inline void emitParents(const StopId stop) noexcept {
        emitBoardingStop(routeParent[stop]);
        for (auto it = firstTied(tiedParents, stop); it != tiedParents.end() && it->key == stop; ++it) {
            if (it->time == R2[stop]) emitBoardingStop(it->value);
        }
    }

    inline void emitBoardingStop(const StopId boardingStop) noexcept {
        if (emitted[boardingStop]) return;
        emitted[boardingStop] = true;
        addShortcut(origin[boardingStop], boardingStop, originEdgeTime[boardingStop]);
        for (auto it = firstTied(tiedOrigins, boardingStop); it != tiedOrigins.end() && it->key == boardingStop; ++it) {
            if (it->time == T1[boardingStop]) addShortcut(it->value, boardingStop, it->edgeTime);
        }
    }

    inline void addShortcut(const StopId from, const StopId to, const int travelTime) noexcept {
        if (from == traceOrigin && to == traceDest) {
            std::cout << "TRACE emit " << from << " -> " << to << " (" << travelTime << "s) from source " << sourceStop << " @" << T1[sourceStop] << std::endl;
        }
        if (!shortcutGraph.hasEdge(from, to)) {
            shortcutGraph.addEdge(from, to).set(TravelTime, travelTime);
        }
    }

private:
    const Data& data;
    DynamicTransferGraph& shortcutGraph;
    const int maxTransferTravelTime;
    StopId sourceStop;

    std::vector<int> R1;    //earliest trip arrival, 1 trip
    std::vector<int> T1;    //earliest boardable time, <= 1 trip (walk, empty transfer or start)
    std::vector<int> R2;    //earliest trip arrival, <= 2 trips
    std::vector<int> best2; //earliest end state T, <= 2 trips
    std::vector<StopId> origin;      //x of the candidate transfer x -> v realising T1[v]
    std::vector<int> originEdgeTime;
    std::vector<StopId> routeParent; //candidate boarding stop realising R2[v]
    std::vector<bool> emitted;
    std::vector<bool> isTouched;
    std::vector<StopId> touched;
    std::vector<Tied> tiedOrigins;
    std::vector<Tied> tiedParents;
    std::vector<StopId> pendingTiedBoard;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
};

}
