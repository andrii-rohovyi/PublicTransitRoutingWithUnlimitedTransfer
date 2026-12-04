#pragma once

#include <algorithm>
#include <iostream>
#include <unordered_map>
#include <vector>

#include "../../../Helpers/Helpers.h"
#include "../../../Helpers/Vector/Vector.h"

#include "../../../DataStructures/Container/Map.h"
#include "../../../DataStructures/Container/IndexedSet.h"
#include "../../../DataStructures/RAPTOR/Data.h"

namespace RAPTOR::FILTRA {

// State-aware one-hop shortcut search for three criteria:
// arrival time, walking time and number of trips.
//
// Same model as StateAwareShortcutSearch (see there): a stop has the states
//   R(v): reached by a TRIP -> may board the next trip OR walk one edge
//   T(v): reached by a WALK -> may ONLY board the next trip (or end there)
// and a walk-arrival never dominates a trip-arrival. Here every state holds a
// Pareto set of (arrival time, walking time) labels instead of a single time.
//
// The search runs from every stop b and every departure time D of a trip at b,
// starting in T(b)@D with walking time 0:
//
//   round 1   board any trip at b departing >= D             -> R1 (walking 0)
//   transfer  R1(x) + one edge (<= radius), or empty         -> T1 (origin x)
//   round 2   board at T1(y)                                  -> R2
//   final     R2(z) + one edge (<= radius), or empty         -> end state T(w)
//
// A candidate (trip, walk x->y, trip) is kept iff there is an end state T(w)
// (w == z or one edge away) where its label is not weakly dominated by a
// journey with <= 1 trip and not strictly dominated by another journey with
// 2 trips. Ties are resolved in favour of emitting the shortcut.
class McStateAwareShortcutSearch {

public:
    using ShortcutMap = std::unordered_map<uint64_t, int>;

    inline static uint64_t shortcutKey(const StopId from, const StopId to) noexcept {
        return (uint64_t(from) << 32) | uint64_t(to);
    }

private:
    // Label of a boardable state T(v). origin == noStop: empty transfer (witness).
    struct TransferLabel {
        int arrivalTime;
        int walk;
        StopId origin;
        StopId board;
        inline int primary() const noexcept {return arrivalTime;}
    };

    struct RouteLabel {
        const StopEvent* trip;
        int walk;
        StopId origin;
        StopId board;
        inline const StopEvent* primary() const noexcept {return trip;}
    };

    // Label of a trip arrival R(v) with 2 trips.
    struct TripLabel {
        int arrivalTime;
        int walk;
        StopId origin;
        StopId board;
        inline int primary() const noexcept {return arrivalTime;}
    };

    struct EndLabel {
        int arrivalTime;
        int walk;
    };

    // Pareto merge that keeps ties: a label is only discarded if it is strictly
    // dominated, if it is a witness equal to an existing label, or if it is a
    // candidate for a shortcut that is already represented with equal values.
    template<typename LABEL>
    inline static bool mergeKeepingTies(std::vector<LABEL>& bag, const LABEL& newLabel) noexcept {
        size_t removed = 0;
        for (size_t i = 0; i < bag.size(); i++) {
            const LABEL& old = bag[i];
            const bool oldLeq = (old.primary() <= newLabel.primary()) && (old.walk <= newLabel.walk);
            const bool newLeq = (newLabel.primary() <= old.primary()) && (newLabel.walk <= old.walk);
            if (oldLeq && newLeq) {
                if (newLabel.origin == noStop) return false;
                if (old.origin == noStop) {
                    bag[i] = newLabel;
                    return true;
                }
                if (old.origin == newLabel.origin && old.board == newLabel.board) return false;
            } else if (oldLeq) {
                return false;
            } else if (newLeq) {
                removed++;
                continue;
            }
            bag[i - removed] = bag[i];
        }
        bag.resize(bag.size() - removed);
        bag.emplace_back(newLabel);
        return true;
    }

public:
    McStateAwareShortcutSearch(const Data& data, ShortcutMap& shortcuts, const int maxTransferTravelTime = INFTY) :
        data(data),
        shortcuts(shortcuts),
        maxTransferTravelTime(maxTransferTravelTime),
        sourceStop(noStop),
        R1(data.numberOfStops(), never),
        T1(data.numberOfStops()),
        R2(data.numberOfStops()),
        E2(data.numberOfStops()),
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

private:
    inline void touch(const StopId stop) noexcept {
        if (isTouched[stop]) return;
        isTouched[stop] = true;
        touched.emplace_back(stop);
    }

    inline void reset() noexcept {
        for (const StopId stop : touched) {
            R1[stop] = never;
            T1[stop].clear();
            R2[stop].clear();
            E2[stop].clear();
            isTouched[stop] = false;
        }
        touched.clear();
        routesServingUpdatedStops.clear();
        stopsReachedByRoute1.clear();
        stopsToBoard2.clear();
        stopsReachedByRoute2.clear();
    }

    // Earliest trip of the route that departs from stopIndex at or after time.
    inline const StopEvent* earliestTrip(const RouteId route, const StopIndex stopIndex, const int time) const noexcept {
        const size_t tripSize = data.numberOfStopsInRoute(route);
        const StopEvent* firstTrip = data.firstTripOfRoute(route);
        const StopEvent* lastTrip = data.lastTripOfRoute(route);
        if (lastTrip[stopIndex].departureTime < time) return nullptr;
        size_t low = 0;
        size_t high = (lastTrip - firstTrip) / tripSize;
        while (low < high) {
            const size_t mid = (low + high) / 2;
            if (firstTrip[mid * tripSize + stopIndex].departureTime >= time) {
                high = mid;
            } else {
                low = mid + 1;
            }
        }
        return firstTrip + low * tripSize;
    }

    inline void runForDepartureTime(const int departureTime) noexcept {
        numberOfDepartures++;
        reset();
        //Start state: T(source) @ departureTime with walking time 0. No initial walk.
        touch(sourceStop);
        T1[sourceStop].emplace_back(TransferLabel{departureTime, 0, noStop, noStop});

        //Round 1: every trip boardable at the source at or after the departure time.
        //All arrivals have walking time 0, so one arrival time per stop suffices.
        for (const RouteSegment& segment : data.routesContainingStop(sourceStop)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            const StopEvent* trip = earliestTrip(segment.routeId, segment.stopIndex, departureTime);
            if (trip == nullptr) continue;
            const StopId* stops = data.stopArrayOfRoute(segment.routeId);
            for (size_t i = segment.stopIndex + 1; i < tripSize; i++) {
                const StopId stop = stops[i];
                if (trip[i].arrivalTime < R1[stop]) {
                    touch(stop);
                    R1[stop] = trip[i].arrivalTime;
                    stopsReachedByRoute1.insert(stop);
                }
            }
        }
        if (stopsReachedByRoute1.empty()) return;

        //Intermediate transfers: the empty transfer, or one edge from a trip arrival.
        //A trip arrival back at the source cannot board earlier than the start state,
        //but unlike the start state it may continue with a walk (handled below).
        for (const StopId stop : stopsReachedByRoute1) {
            if (stop == sourceStop) continue;
            T1[stop].emplace_back(TransferLabel{R1[stop], 0, noStop, noStop});
            stopsToBoard2.insert(stop);
        }
        for (const StopId stop : stopsReachedByRoute1) {
            const int baseTime = R1[stop];
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to) || to == stop || to == sourceStop) continue;
                const StopId toStop = StopId(to);
                const int arrivalTime = baseTime + travelTime;
                //Strictly dominated by the trip arrival at toStop.
                if (R1[toStop] < arrivalTime || (R1[toStop] == arrivalTime && travelTime > 0)) continue;
                touch(toStop);
                if (mergeKeepingTies(T1[toStop], TransferLabel{arrivalTime, travelTime, stop, noStop})) {
                    stopsToBoard2.insert(toStop);
                }
            }
        }

        //Round 2.
        for (const StopId stop : stopsToBoard2) {
            for (const RouteSegment& route : data.routesContainingStop(stop)) {
                if (route.stopIndex + 1 == data.numberOfStopsInRoute(route.routeId)) continue;
                if (routesServingUpdatedStops.contains(route.routeId)) {
                    routesServingUpdatedStops[route.routeId] = std::min(routesServingUpdatedStops[route.routeId], route.stopIndex);
                } else {
                    routesServingUpdatedStops.insert(route.routeId, route.stopIndex);
                }
            }
        }
        scanRoutes2();

        finalPhase();
    }

    inline void scanRoutes2() noexcept {
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            StopIndex stopIndex = routesServingUpdatedStops[route];
            const size_t tripSize = data.numberOfStopsInRoute(route);
            const StopId* stops = data.stopArrayOfRoute(route);
            routeBag.clear();
            while (true) {
                const StopId stop = stops[stopIndex];
                //Alight. A 2-trip arrival that is not earlier than the 1-trip arrival
                //(walking time 0) is dominated.
                for (const RouteLabel& label : routeBag) {
                    const int arrivalTime = label.trip[stopIndex].arrivalTime;
                    if (arrivalTime >= R1[stop]) continue;
                    touch(stop);
                    if (mergeKeepingTies(R2[stop], TripLabel{arrivalTime, label.walk, label.origin, label.board})) {
                        stopsReachedByRoute2.insert(stop);
                    }
                }
                if (stopIndex + 1 >= tripSize) break;
                //Board.
                if (stopsToBoard2.contains(stop)) {
                    for (const TransferLabel& label : T1[stop]) {
                        const StopEvent* trip = earliestTrip(route, stopIndex, label.arrivalTime);
                        if (trip == nullptr) continue;
                        mergeKeepingTies(routeBag, RouteLabel{trip, label.walk, label.origin, stop});
                    }
                }
                stopIndex++;
            }
        }
    }

    inline bool dominatedByAtMostOneTrip(const StopId stop, const int arrivalTime, const int walk) const noexcept {
        for (const TransferLabel& label : T1[stop]) {
            if (label.arrivalTime <= arrivalTime && label.walk <= walk) return true;
        }
        return false;
    }

    inline void addEndLabel(const StopId stop, const int arrivalTime, const int walk) noexcept {
        if (dominatedByAtMostOneTrip(stop, arrivalTime, walk)) return;
        std::vector<EndLabel>& bag = E2[stop];
        size_t removed = 0;
        for (size_t i = 0; i < bag.size(); i++) {
            if (bag[i].arrivalTime <= arrivalTime && bag[i].walk <= walk) return;
            if (arrivalTime <= bag[i].arrivalTime && walk <= bag[i].walk) {
                removed++;
                continue;
            }
            bag[i - removed] = bag[i];
        }
        bag.resize(bag.size() - removed);
        bag.emplace_back(EndLabel{arrivalTime, walk});
        touch(stop);
    }

    inline bool unbeaten(const StopId stop, const int arrivalTime, const int walk) const noexcept {
        if (dominatedByAtMostOneTrip(stop, arrivalTime, walk)) return false;
        for (const EndLabel& label : E2[stop]) {
            if (label.arrivalTime <= arrivalTime && label.walk <= walk && (label.arrivalTime < arrivalTime || label.walk < walk)) return false;
        }
        return true;
    }

    inline void finalPhase() noexcept {
        if (stopsReachedByRoute2.empty()) return;
        //Pass 1: Pareto sets of end states T(w) over all journeys with 2 trips.
        for (const StopId stop : stopsReachedByRoute2) {
            for (const TripLabel& label : R2[stop]) {
                addEndLabel(stop, label.arrivalTime, label.walk);
                for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                    const int travelTime = data.transferGraph.get(TravelTime, edge);
                    if (travelTime > maxTransferTravelTime) break;
                    const Vertex to = data.transferGraph.get(ToVertex, edge);
                    if (!data.isStop(to) || to == stop) continue;
                    const int arrivalTime = label.arrivalTime + travelTime;
                    if (arrivalTime >= R1[to]) continue;
                    addEndLabel(StopId(to), arrivalTime, label.walk + travelTime);
                }
            }
        }

        //Pass 2: a candidate survives if it is unbeaten in some end state.
        for (const StopId stop : stopsReachedByRoute2) {
            for (const TripLabel& label : R2[stop]) {
                if (label.origin == noStop) continue;
                const uint64_t key = shortcutKey(label.origin, label.board);
                if (shortcuts.contains(key)) continue;
                if (survives(stop, label)) shortcuts.emplace(key, label.walk);
            }
        }
    }

    inline bool survives(const StopId stop, const TripLabel& label) const noexcept {
        if (unbeaten(stop, label.arrivalTime, label.walk)) return true;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const int travelTime = data.transferGraph.get(TravelTime, edge);
            if (travelTime > maxTransferTravelTime) break;
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to) || to == stop) continue;
            const int arrivalTime = label.arrivalTime + travelTime;
            if (arrivalTime >= R1[to]) continue;
            if (unbeaten(StopId(to), arrivalTime, label.walk + travelTime)) return true;
        }
        return false;
    }

private:
    const Data& data;
    ShortcutMap& shortcuts;
    const int maxTransferTravelTime;
    StopId sourceStop;

    std::vector<int> R1;                           //earliest trip arrival with 1 trip (walking time 0)
    std::vector<std::vector<TransferLabel>> T1;    //boardable states with <= 1 trip
    std::vector<std::vector<TripLabel>> R2;        //trip arrivals with 2 trips
    std::vector<std::vector<EndLabel>> E2;         //end states T with 2 trips
    std::vector<RouteLabel> routeBag;
    std::vector<bool> isTouched;
    std::vector<StopId> touched;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
};

}
