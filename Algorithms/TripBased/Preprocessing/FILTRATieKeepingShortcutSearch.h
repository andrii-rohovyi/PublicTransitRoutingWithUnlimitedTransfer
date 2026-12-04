#pragma once

#include <algorithm>
#include <vector>

#include "../../../Helpers/Helpers.h"
#include "../../../Helpers/Vector/Vector.h"

#include "../../../DataStructures/Container/Map.h"
#include "../../../DataStructures/Container/IndexedSet.h"
#include "../../../DataStructures/RAPTOR/Data.h"
#include "../../../DataStructures/TripBased/Shortcut.h"

namespace TripBased {

// State-aware one-hop FILTRA shortcut search with event-to-event output, as a
// transfer generation phase for Trip-Based Routing on non-transitive footpaths.
//
// Model (see RAPTOR::FILTRA::StateAwareShortcutSearch): a stop has the states
//   R(v): reached by a TRIP -> may board the next trip OR walk one edge
//   T(v): reached by a WALK -> may ONLY board the next trip (or end there)
// and a walk-arrival never dominates a trip-arrival.
//
// For every stop b and every departure time D of a trip at b, starting in T(b)@D:
//
//   round 1   board any trip at b departing >= D             -> R1 (arrival events)
//   transfer  R1(x) + one edge (<= radius), or empty         -> T1 (origins x)
//   round 2   board at T1(y)                                  -> R2 (boarding events)
//   final     R2(z) + one edge (<= radius), or empty         -> end state T(w)
//
// Every journey with 2 trips is a candidate, including those that change
// trips at the same stop (Trip-Based needs these transfers explicitly). A
// candidate is kept iff there is an end state T(w) (w == z or one edge away)
// where it is strictly earlier than every journey with <= 1 trip and no later
// than every other journey with 2 trips. Ties keep all tied transfers.
//
// The output is a list of transfers (arrival event of trip 1 at x) ->
// (departure event of trip 2 at y). The transfer graph of the RAPTOR data must
// have its edges sorted by travel time.
class FILTRATieKeepingShortcutSearch {

private:
    struct Origin {
        StopId stop;
        int travelTime;
    };

public:
    // preferShortWalks: among journeys with equal arrival time, only those with the
    // least walking time are kept (walking time is a tie-breaker, not a criterion),
    // and among equally good boarding stops of the same trip the last one is used.
    FILTRATieKeepingShortcutSearch(const RAPTOR::Data& data, const int maxTransferTravelTime = INFTY, const bool preferShortWalks = false) :
        data(data),
        maxTransferTravelTime(maxTransferTravelTime),
        preferShortWalks(preferShortWalks),
        sourceStop(noStop),
        R1(data.numberOfStops(), never),
        T1(data.numberOfStops(), never),
        R2(data.numberOfStops(), never),
        best2(data.numberOfStops(), never),
        T1walk(data.numberOfStops(), 0),
        R2walk(data.numberOfStops(), 0),
        best2walk(data.numberOfStops(), 0),
        events1(data.numberOfStops()),
        origins(data.numberOfStops()),
        boardings(data.numberOfStops()),
        isTouched(data.numberOfStops(), false),
        routesServingUpdatedStops(data.numberOfRoutes()),
        stopsReachedByRoute1(data.numberOfStops()),
        stopsToBoard2(data.numberOfStops()),
        stopsReachedByRoute2(data.numberOfStops()) {
        Assert(data.hasImplicitBufferTimes(), "Shortcut search requires implicit departure buffer times!");
    }

    // Appends the transfers found from this source to the shortcut list (with duplicates).
    inline void run(const StopId source, std::vector<Shortcut>& shortcutList) noexcept {
        sourceStop = source;
        shortcuts = &shortcutList;
        std::vector<int> departures;
        for (const RAPTOR::RouteSegment& segment : data.routesContainingStop(source)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            for (const RAPTOR::StopEvent* trip = data.firstTripOfRoute(segment.routeId); trip <= data.lastTripOfRoute(segment.routeId); trip += tripSize) {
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
            R2[stop] = never;
            best2[stop] = never;
            T1walk[stop] = 0;
            R2walk[stop] = 0;
            best2walk[stop] = 0;
            events1[stop].clear();
            origins[stop].clear();
            boardings[stop].clear();
            isTouched[stop] = false;
        }
        touched.clear();
        routesServingUpdatedStops.clear();
        stopsReachedByRoute1.clear();
        stopsToBoard2.clear();
        stopsReachedByRoute2.clear();
    }

    inline StopEventId eventId(const RAPTOR::StopEvent* event) const noexcept {
        return StopEventId(event - &(data.stopEvents[0]));
    }

    // Earliest trip of the route that departs from stopIndex at or after time.
    inline const RAPTOR::StopEvent* earliestTrip(const RouteId route, const StopIndex stopIndex, const int time) const noexcept {
        const size_t tripSize = data.numberOfStopsInRoute(route);
        const RAPTOR::StopEvent* firstTrip = data.firstTripOfRoute(route);
        const RAPTOR::StopEvent* lastTrip = data.lastTripOfRoute(route);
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
        //Start state: T(source) @ departureTime. No initial walk.
        touch(sourceStop);
        T1[sourceStop] = departureTime;

        //Round 1: every trip boardable at the source at or after the departure time.
        for (const RAPTOR::RouteSegment& segment : data.routesContainingStop(sourceStop)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            const RAPTOR::StopEvent* trip = earliestTrip(segment.routeId, segment.stopIndex, departureTime);
            if (trip == nullptr) continue;
            const StopId* stops = data.stopArrayOfRoute(segment.routeId);
            for (size_t i = segment.stopIndex + 1; i < tripSize; i++) {
                const StopId stop = stops[i];
                const int arrivalTime = trip[i].arrivalTime;
                if (arrivalTime < R1[stop]) {
                    touch(stop);
                    R1[stop] = arrivalTime;
                    events1[stop].clear();
                    events1[stop].emplace_back(eventId(trip + i));
                    stopsReachedByRoute1.insert(stop);
                } else if (arrivalTime == R1[stop]) {
                    const StopEventId event = eventId(trip + i);
                    if (!Vector::contains(events1[stop], event)) events1[stop].emplace_back(event);
                }
            }
        }
        if (stopsReachedByRoute1.empty()) return;

        //Intermediate transfers: the empty transfer, or one edge from a trip arrival.
        //A trip arrival back at the source cannot board earlier than the start state.
        for (const StopId stop : stopsReachedByRoute1) {
            if (stop == sourceStop) continue;
            T1[stop] = R1[stop];
            origins[stop].emplace_back(Origin{stop, 0});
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
                const int walk = preferShortWalks ? travelTime : 0;
                if (arrivalTime < T1[toStop] || (arrivalTime == T1[toStop] && walk < T1walk[toStop])) {
                    touch(toStop);
                    T1[toStop] = arrivalTime;
                    T1walk[toStop] = walk;
                    origins[toStop].clear();
                    origins[toStop].emplace_back(Origin{stop, travelTime});
                    stopsToBoard2.insert(toStop);
                } else if (arrivalTime == T1[toStop] && walk == T1walk[toStop]) {
                    origins[toStop].emplace_back(Origin{stop, travelTime});
                }
            }
        }

        //Round 2.
        for (const StopId stop : stopsToBoard2) {
            for (const RAPTOR::RouteSegment& route : data.routesContainingStop(stop)) {
                if (route.stopIndex + 1 == data.numberOfStopsInRoute(route.routeId)) continue;
                if (data.lastTripOfRoute(route.routeId)[route.stopIndex].departureTime < T1[stop]) continue;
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
            const RAPTOR::StopEvent* trip = nullptr;
            int tripWalk = 0;
            boardIndices.clear();
            while (true) {
                const StopId stop = stops[stopIndex];
                if (trip != nullptr) {
                    //Alight. Must be strictly earlier than the arrival with 1 trip.
                    const int arrivalTime = trip[stopIndex].arrivalTime;
                    if (arrivalTime < R1[stop]) {
                        if (arrivalTime < R2[stop] || (arrivalTime == R2[stop] && tripWalk < R2walk[stop])) {
                            touch(stop);
                            R2[stop] = arrivalTime;
                            R2walk[stop] = tripWalk;
                            boardings[stop].clear();
                            stopsReachedByRoute2.insert(stop);
                        }
                        if (arrivalTime == R2[stop] && tripWalk == R2walk[stop]) {
                            for (const StopIndex boardIndex : boardIndices) {
                                boardings[stop].emplace_back(eventId(trip + boardIndex));
                            }
                        }
                    }
                }
                if (stopIndex + 1 >= tripSize) break;
                //Board.
                if (stopsToBoard2.contains(stop)) {
                    const RAPTOR::StopEvent* newTrip = earliestTrip(route, stopIndex, T1[stop]);
                    if (newTrip != nullptr) {
                        if (trip == nullptr || newTrip < trip || (newTrip == trip && T1walk[stop] < tripWalk)) {
                            trip = newTrip;
                            tripWalk = T1walk[stop];
                            boardIndices.clear();
                            boardIndices.emplace_back(stopIndex);
                        } else if (newTrip == trip && T1walk[stop] == tripWalk) {
                            //Same trip, same walking time: with the tie-breaker, board as late as
                            //possible (stops in between were already served by the earlier boarding).
                            if (preferShortWalks) boardIndices.clear();
                            boardIndices.emplace_back(stopIndex);
                        }
                    }
                }
                stopIndex++;
            }
        }
    }

    inline void finalPhase() noexcept {
        if (stopsReachedByRoute2.empty()) return;
        //Pass 1: best end state T(w) over all journeys with 2 trips.
        for (const StopId stop : stopsReachedByRoute2) {
            const int baseTime = R2[stop];
            const int baseWalk = R2walk[stop];
            if (baseTime < best2[stop] || (baseTime == best2[stop] && baseWalk < best2walk[stop])) {
                best2[stop] = baseTime;
                best2walk[stop] = baseWalk;
            }
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to)) continue;
                const int arrivalTime = baseTime + travelTime;
                const int walk = baseWalk + (preferShortWalks ? travelTime : 0);
                if (arrivalTime < best2[to] || (arrivalTime == best2[to] && walk < best2walk[to])) {
                    touch(StopId(to));
                    best2[to] = arrivalTime;
                    best2walk[to] = walk;
                }
            }
        }
        //Pass 2: a candidate survives if it is unbeaten in some end state.
        for (const StopId stop : stopsReachedByRoute2) {
            if (survives(stop)) emit(stop);
        }
    }

    inline bool survives(const StopId stop) const noexcept {
        const int baseTime = R2[stop];
        const int baseWalk = R2walk[stop];
        if (baseTime < T1[stop] && (baseTime < best2[stop] || (baseTime == best2[stop] && baseWalk <= best2walk[stop]))) return true;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const int travelTime = data.transferGraph.get(TravelTime, edge);
            if (travelTime > maxTransferTravelTime) break;
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            const int arrivalTime = baseTime + travelTime;
            const int walk = baseWalk + (preferShortWalks ? travelTime : 0);
            if (arrivalTime < T1[to] && (arrivalTime < best2[to] || (arrivalTime == best2[to] && walk <= best2walk[to]))) return true;
        }
        return false;
    }

    inline void emit(const StopId stop) noexcept {
        for (const StopEventId toEvent : boardings[stop]) {
            const StopId boardStop = stopOfEvent(toEvent);
            for (const Origin& origin : origins[boardStop]) {
                for (const StopEventId fromEvent : events1[origin.stop]) {
                    shortcuts->emplace_back(fromEvent, toEvent, origin.travelTime);
                }
            }
        }
    }

    inline StopId stopOfEvent(const StopEventId event) const noexcept {
        //Route of the event: last route whose first stop event is <= event.
        const auto it = std::upper_bound(data.firstStopEventOfRoute.begin(), data.firstStopEventOfRoute.end(), size_t(event));
        const RouteId route = RouteId(it - data.firstStopEventOfRoute.begin() - 1);
        const size_t index = (event - data.firstStopEventOfRoute[route]) % data.numberOfStopsInRoute(route);
        return data.stopArrayOfRoute(route)[index];
    }

private:
    const RAPTOR::Data& data;
    const int maxTransferTravelTime;
    const bool preferShortWalks;
    StopId sourceStop;
    std::vector<Shortcut>* shortcuts = nullptr;

    std::vector<int> R1;    //earliest trip arrival, 1 trip
    std::vector<int> T1;    //earliest boardable time, <= 1 trip
    std::vector<int> R2;    //earliest trip arrival with 2 trips (only if earlier than R1)
    std::vector<int> best2; //earliest end state T with 2 trips
    std::vector<int> T1walk;    //walking time of the journeys realising T1 (tie-breaker)
    std::vector<int> R2walk;    //walking time of the journeys realising R2 (tie-breaker)
    std::vector<int> best2walk; //walking time of the journeys realising best2 (tie-breaker)
    std::vector<std::vector<StopEventId>> events1;   //arrival events realising R1
    std::vector<std::vector<Origin>> origins;        //transfers x -> v realising T1[v]
    std::vector<std::vector<StopEventId>> boardings; //departure events of trip 2 realising R2
    std::vector<StopIndex> boardIndices;
    std::vector<bool> isTouched;
    std::vector<StopId> touched;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
};

}
