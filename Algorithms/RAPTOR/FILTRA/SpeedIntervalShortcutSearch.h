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

// State-aware one-hop shortcut search for a whole interval of transfer speeds.
//
// Every footpath edge has two travel times: fast[e] (at the highest speed of the
// interval) and slow[e] (at the lowest speed). The search marks every edge that
// may be a required intermediate transfer at SOME speed inside the interval:
//
//   witnesses  are evaluated pessimistically (slow travel times),
//   candidates are evaluated optimistically  (fast travel times).
//
// At any speed v of the interval the real arrival time of a witness is at most
// its pessimistic one and the real arrival time of a candidate is at least its
// optimistic one. Hence a candidate that is beaten here is beaten at every
// speed of the interval, and the marked edges are a superset of the edges that
// StateAwareShortcutSearch finds at any single speed of the interval.
// With fast == slow the search degenerates to a single-speed search.
//
// Model per source stop b and departure time D (see StateAwareShortcutSearch):
//   round 1   board any trip at b departing >= D             -> R1
//   transfer  R1(x) + one edge, or empty                     -> T1
//   round 2   board at T1(y)                                 -> R2
//   final     R2(z) + one edge, or empty                     -> end state T(w)
class SpeedIntervalShortcutSearch {

private:
    struct Candidate {
        StopId stop;
        Edge edge;
        int arrivalTime;
    };

public:
    SpeedIntervalShortcutSearch(const Data& data, const std::vector<int>& fast, const std::vector<int>& slow, std::vector<uint8_t>& needed) :
        data(data),
        fast(fast),
        slow(slow),
        needed(needed),
        maxSlack(0),
        sourceStop(noStop),
        R1(data.numberOfStops(), never),
        T1(data.numberOfStops(), never),
        candidateTime(data.numberOfStops(), never),
        R2(data.numberOfStops(), never),
        best2(data.numberOfStops(), never),
        isTouched(data.numberOfStops(), false),
        routesServingUpdatedStops(data.numberOfRoutes()),
        stopsReachedByRoute1(data.numberOfStops()),
        stopsToBoard2(data.numberOfStops()),
        stopsReachedByRoute2(data.numberOfStops()) {
        Assert(data.hasImplicitBufferTimes(), "Shortcut search requires implicit departure buffer times!");
        for (size_t e = 0; e < fast.size(); e++) maxSlack = std::max(maxSlack, slow[e] - fast[e]);
    }

    inline void run(const StopId source) noexcept {
        sourceStop = source;
        std::vector<int> departures;
        for (const RouteSegment& segment : data.routesContainingStop(source)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            for (const StopEvent* trip = data.firstTripOfRoute(segment.routeId); trip <= data.lastTripOfRoute(segment.routeId); trip += tripSize) {
                departures.emplace_back(trip[segment.stopIndex].departureTime);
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
            T1[stop] = never;
            candidateTime[stop] = never;
            R2[stop] = never;
            best2[stop] = never;
            isTouched[stop] = false;
        }
        touched.clear();
        candidates.clear();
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

        //Round 1 does not depend on the transfer speed.
        collectRoutes(sourceStop, departureTime);
        scanRoutes<1>();

        //Intermediate transfers. T1 is pessimistic (slow), candidates are optimistic (fast).
        for (const StopId stop : stopsReachedByRoute1) {
            T1[stop] = std::min(T1[stop], R1[stop]);
            R2[stop] = R1[stop];
            if (stop != sourceStop) stopsToBoard2.insert(stop);
        }
        for (const StopId stop : stopsReachedByRoute1) {
            const int baseTime = R1[stop];
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to) || to == stop) continue;
                const StopId toStop = StopId(to);
                if (toStop == sourceStop) continue;
                touch(toStop);
                T1[toStop] = std::min(T1[toStop], baseTime + slow[edge]);
                stopsToBoard2.insert(toStop);
                candidates.emplace_back(Candidate{toStop, edge, baseTime + fast[edge]});
            }
        }
        //An edge can only realise the earliest arrival at its head for some speed
        //if its optimistic arrival is not later than the pessimistic earliest arrival.
        size_t kept = 0;
        for (const Candidate& candidate : candidates) {
            if (candidate.arrivalTime > T1[candidate.stop]) continue;
            candidateTime[candidate.stop] = std::min(candidateTime[candidate.stop], candidate.arrivalTime);
            candidates[kept++] = candidate;
        }
        candidates.resize(kept);
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) {return (a.stop < b.stop) || (a.stop == b.stop && a.arrivalTime < b.arrivalTime);});

        //Round 2, pessimistic (witnesses).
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
            bool boarded = false;
            while (stopIndex < tripSize - 1) {
                if (canBoard<ROUND>(stop)) {
                    const int boardTime = T1[stop];
                    if (!boarded) {
                        if (trip[stopIndex].departureTime >= boardTime) {
                            boarded = true;
                            while ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= boardTime)) {
                                trip -= tripSize;
                            }
                        }
                    } else {
                        while ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= boardTime)) {
                            trip -= tripSize;
                        }
                    }
                }
                stopIndex++;
                stop = stops[stopIndex];
                if (!boarded) continue;
                const int arrivalTime = trip[stopIndex].arrivalTime;
                if constexpr (ROUND == 1) {
                    if (arrivalTime < R1[stop]) {
                        touch(stop);
                        R1[stop] = arrivalTime;
                        stopsReachedByRoute1.insert(stop);
                    }
                } else {
                    if (arrivalTime < R2[stop]) {
                        touch(stop);
                        R2[stop] = arrivalTime;
                        stopsReachedByRoute2.insert(stop);
                    }
                }
            }
        }
    }

    inline void finalPhase() noexcept {
        if (candidates.empty()) return;
        //Pessimistic best end state T(w) over all journeys with <= 2 trips.
        const auto relax = [&](const StopId stop) {
            const int baseTime = R2[stop];
            if (baseTime < best2[stop]) best2[stop] = baseTime;
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to)) continue;
                const int arrivalTime = baseTime + slow[edge];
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

        //Optimistic candidates: every candidate edge boards at its own optimistic arrival time.
        //Candidates are sorted by stop and arrival time; a later arrival cannot survive if an earlier one does not.
        size_t i = 0;
        while (i < candidates.size()) {
            const StopId stop = candidates[i].stop;
            bool alive = true;
            int testedTime = -never;
            for (; i < candidates.size() && candidates[i].stop == stop; i++) {
                if (!alive) continue;
                const Candidate& candidate = candidates[i];
                if (candidate.arrivalTime != testedTime) {
                    if (needed[candidate.edge]) continue;
                    testedTime = candidate.arrivalTime;
                    alive = candidateSurvives(stop, candidate.arrivalTime);
                    if (!alive) continue;
                }
                needed[candidate.edge] = 1;
            }
        }
    }

    inline bool candidateSurvives(const StopId boardingStop, const int boardTime) const noexcept {
        for (const RouteSegment& segment : data.routesContainingStop(boardingStop)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            const StopEvent* firstTrip = data.firstTripOfRoute(segment.routeId);
            const StopEvent* lastTrip = data.lastTripOfRoute(segment.routeId);
            if (lastTrip[segment.stopIndex].departureTime < boardTime) continue;
            //Earliest trip departing at or after boardTime (departures are sorted along the trips of a route).
            size_t low = 0;
            size_t high = (lastTrip - firstTrip) / tripSize;
            while (low < high) {
                const size_t mid = (low + high) / 2;
                if (firstTrip[mid * tripSize + segment.stopIndex].departureTime >= boardTime) {
                    high = mid;
                } else {
                    low = mid + 1;
                }
            }
            const StopEvent* trip = firstTrip + low * tripSize;
            const StopId* stops = data.stopArrayOfRoute(segment.routeId);
            for (size_t index = segment.stopIndex + 1; index < tripSize; index++) {
                const StopId stop = stops[index];
                const int arrivalTime = trip[index].arrivalTime;
                if (R2[stop] != never && arrivalTime > R2[stop] + maxSlack) continue;
                if (survives(stop, arrivalTime)) return true;
            }
        }
        return false;
    }

    //Unbeaten in some end state: strictly earlier than every journey with <= 1 trip,
    //no later than every journey with 2 trips.
    inline bool survives(const StopId stop, const int baseTime) const noexcept {
        if (baseTime < T1[stop] && baseTime <= best2[stop]) return true;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            const int arrivalTime = baseTime + fast[edge];
            if (arrivalTime < T1[to] && arrivalTime <= best2[to]) return true;
        }
        return false;
    }

private:
    const Data& data;
    const std::vector<int>& fast;
    const std::vector<int>& slow;
    std::vector<uint8_t>& needed;
    int maxSlack;
    StopId sourceStop;

    std::vector<int> R1;            //earliest trip arrival, 1 trip
    std::vector<int> T1;            //pessimistic earliest boardable time, <= 1 trip
    std::vector<int> candidateTime; //optimistic earliest arrival over the candidate edges
    std::vector<int> R2;            //pessimistic earliest trip arrival, <= 2 trips
    std::vector<int> best2;         //pessimistic earliest end state T, <= 2 trips
    std::vector<bool> isTouched;
    std::vector<StopId> touched;
    std::vector<Candidate> candidates;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
};

}
