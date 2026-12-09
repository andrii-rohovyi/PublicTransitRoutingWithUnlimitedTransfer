#pragma once

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

#include "../../../Helpers/Helpers.h"
#include "../../../Helpers/Vector/Vector.h"

#include "../../../DataStructures/Container/Map.h"
#include "../../../DataStructures/Container/IndexedSet.h"
#include "../../../DataStructures/RAPTOR/Data.h"

namespace RAPTOR::FILTRA {

// One-hop shortcut search that annotates every shortcut with the range of transfer
// speeds [vMin, vMax] for which it may be required (in the spirit of Delay-ULTRA,
// which annotates shortcuts with the range of delays for which they are required).
//
// Footpath edges carry a distance; the travel time at speed v is ceil(distance / v).
// One search per source stop b and departure time D covers the whole range [lowSpeed, highSpeed]:
//
//   round 1   board any trip at b departing >= D (independent of the speed)   -> R1
//   round 2   a candidate walks x -> y (R1(x) + distance / v) and boards trip k of a route at y.
//             It is feasible iff v >= s_k = distance / (departure_k(y) - R1(x)): the candidate
//             has an analytic minimum speed. Once v reaches the minimum speed s_(k-1) of the
//             previous trip of the same route at y, that earlier trip is boarded instead, which
//             is never worse. Hence trip k is the one boarded at y exactly for v in [s_k, s_(k-1)).
//   pruning   a candidate with speed range [lo, hi] is dropped if it is beaten in every end state
//             even when it walks at speed hi while all witnesses walk at a grid speed g <= lo.
//
// The speed range of a shortcut edge is the hull of the ranges of its surviving candidates.
// The set of edges whose range contains v is a superset of the shortcuts required at speed v.
class SpeedRangeShortcutSearch {

public:
    struct SharedData {
        SharedData(const Data& data, const std::vector<double>& gridSpeeds, const double highSpeed) :
            gridSpeeds(gridSpeeds),
            lowSpeed(gridSpeeds.front()),
            highSpeed(highSpeed),
            distance(data.transferGraph.numEdges()),
            slowTime(gridSpeeds.size(), std::vector<int>(data.transferGraph.numEdges())),
            maxDistance(data.numberOfStops(), 0) {
            for (const Vertex from : data.transferGraph.vertices()) {
                for (const Edge edge : data.transferGraph.edgesFrom(from)) {
                    distance[edge] = data.transferGraph.get(TravelTime, edge);
                    if (data.isStop(from)) maxDistance[from] = std::max(maxDistance[from], distance[edge]);
                    for (size_t g = 0; g < gridSpeeds.size(); g++) slowTime[g][edge] = travelTime(distance[edge], gridSpeeds[g]);
                }
            }
        }

        inline static int travelTime(const int distance, const double speedInKMH) noexcept {
            return int(std::ceil(distance * 3.6 / speedInKMH - 1e-9));
        }

        inline uint64_t binMask(const double low, const double high) const noexcept {
            const int first = bin(low);
            const int last = bin(high);
            const uint64_t upTo = (last == 63) ? ~uint64_t(0) : ((uint64_t(1) << (last + 1)) - 1);
            return upTo & ~((uint64_t(1) << first) - 1);
        }

        inline int bin(const double speed) const noexcept {
            const int result = int(64 * std::log(speed / lowSpeed) / std::log(highSpeed / lowSpeed));
            return std::min(63, std::max(0, result));
        }

        std::vector<double> gridSpeeds;
        double lowSpeed;
        double highSpeed;
        std::vector<int> distance;
        std::vector<std::vector<int>> slowTime;
        std::vector<int> maxDistance;
    };

    struct Result {
        Result(const size_t numEdges = 0) : minSpeed(numEdges, 1e30f), maxSpeed(numEdges, -1.0f), bins(numEdges, 0) {}

        inline void add(const size_t edge, const double low, const double high, const uint64_t mask) noexcept {
            minSpeed[edge] = std::min(minSpeed[edge], float(low));
            maxSpeed[edge] = std::max(maxSpeed[edge], float(high));
            bins[edge] |= mask;
        }

        inline void merge(const Result& other) noexcept {
            for (size_t e = 0; e < bins.size(); e++) {
                minSpeed[e] = std::min(minSpeed[e], other.minSpeed[e]);
                maxSpeed[e] = std::max(maxSpeed[e], other.maxSpeed[e]);
                bins[e] |= other.bins[e];
            }
        }

        std::vector<float> minSpeed;
        std::vector<float> maxSpeed;
        std::vector<uint64_t> bins;
    };

private:
    struct Incoming {
        StopId stop;
        int baseTime;
        int distance;
        Edge edge;
    };

public:
    SpeedRangeShortcutSearch(const Data& data, const SharedData& shared, Result& result) :
        data(data),
        shared(shared),
        result(result),
        numberOfGridSpeeds(shared.gridSpeeds.size()),
        sourceStop(noStop),
        R1(data.numberOfStops(), never),
        T1(numberOfGridSpeeds, std::vector<int>(data.numberOfStops(), never)),
        R2(numberOfGridSpeeds, std::vector<int>(data.numberOfStops(), never)),
        best2(numberOfGridSpeeds, std::vector<int>(data.numberOfStops(), never)),
        isTouched(data.numberOfStops(), false),
        routesServingUpdatedStops(data.numberOfRoutes()),
        stopsReachedByRoute1(data.numberOfStops()),
        stopsToBoard2(data.numberOfStops()),
        stopsReachedByRoute2(data.numberOfStops()) {
        Assert(data.hasImplicitBufferTimes(), "Shortcut search requires implicit departure buffer times!");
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
    inline size_t getNumberOfCandidates() const noexcept {return numberOfCandidates;}
    inline size_t getNumberOfSurvivors() const noexcept {return numberOfSurvivors;}

private:
    inline void touch(const StopId stop) noexcept {
        if (isTouched[stop]) return;
        isTouched[stop] = true;
        touched.emplace_back(stop);
    }

    inline void reset() noexcept {
        for (const StopId stop : touched) {
            R1[stop] = never;
            for (size_t g = 0; g < numberOfGridSpeeds; g++) {
                T1[g][stop] = never;
                R2[g][stop] = never;
                best2[g][stop] = never;
            }
            isTouched[stop] = false;
        }
        touched.clear();
        incoming.clear();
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
        for (size_t g = 0; g < numberOfGridSpeeds; g++) T1[g][sourceStop] = departureTime;

        //Round 1 does not depend on the transfer speed.
        collectRoutes(sourceStop, departureTime);
        scanRoutes<1>(0);

        //Earliest boardable times for the witnesses at every grid speed.
        for (const StopId stop : stopsReachedByRoute1) {
            for (size_t g = 0; g < numberOfGridSpeeds; g++) {
                T1[g][stop] = std::min(T1[g][stop], R1[stop]);
                R2[g][stop] = R1[stop];
            }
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
                for (size_t g = 0; g < numberOfGridSpeeds; g++) {
                    T1[g][toStop] = std::min(T1[g][toStop], baseTime + shared.slowTime[g][edge]);
                }
                stopsToBoard2.insert(toStop);
                incoming.emplace_back(Incoming{toStop, baseTime, shared.distance[edge], edge});
            }
        }
        if (incoming.empty()) return;

        //Witnesses: one pessimistic second round per grid speed.
        for (size_t g = 0; g < numberOfGridSpeeds; g++) {
            routesServingUpdatedStops.clear();
            stopsReachedByRoute2.clear();
            for (const StopId stop : stopsToBoard2) {
                collectRoutes(stop, T1[g][stop]);
            }
            scanRoutes<2>(g);
            for (const StopId stop : stopsReachedByRoute2) relaxFinalTransfers(g, stop);
            for (const StopId stop : stopsReachedByRoute1) {
                if (!stopsReachedByRoute2.contains(stop)) relaxFinalTransfers(g, stop);
            }
        }

        candidatePhase();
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
    inline void scanRoutes(const size_t g) noexcept {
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
                    const int boardTime = T1[g][stop];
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
                    if (arrivalTime < R2[g][stop]) {
                        touch(stop);
                        R2[g][stop] = arrivalTime;
                        stopsReachedByRoute2.insert(stop);
                    }
                }
            }
        }
    }

    //Pessimistic best end state T(w) over all journeys with <= 2 trips at grid speed g.
    inline void relaxFinalTransfers(const size_t g, const StopId stop) noexcept {
        const int baseTime = R2[g][stop];
        if (baseTime < best2[g][stop]) best2[g][stop] = baseTime;
        const std::vector<int>& slow = shared.slowTime[g];
        std::vector<int>& best = best2[g];
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            const int arrivalTime = baseTime + slow[edge];
            if (arrivalTime < best[to]) {
                touch(StopId(to));
                best[to] = arrivalTime;
            }
        }
    }

    inline void candidatePhase() noexcept {
        std::sort(incoming.begin(), incoming.end(), [](const Incoming& a, const Incoming& b) {
            return std::tie(a.stop, a.baseTime, a.distance) < std::tie(b.stop, b.baseTime, b.distance);
        });
        size_t begin = 0;
        while (begin < incoming.size()) {
            const StopId stop = incoming[begin].stop;
            //Only edges that are not dominated in (trip arrival at the tail, distance) can be the first to catch a trip.
            front.clear();
            int minDistance = intMax;
            size_t end = begin;
            for (; end < incoming.size() && incoming[end].stop == stop; end++) {
                if (incoming[end].distance >= minDistance) continue;
                minDistance = incoming[end].distance;
                front.emplace_back(incoming[end]);
            }
            begin = end;
            processBoardingStop(stop);
        }
    }

    inline void processBoardingStop(const StopId stop) noexcept {
        const int freeTime = R1[stop]; //boardable without any transfer from this time on
        int earliestArrival = never;
        for (const Incoming& in : front) {
            earliestArrival = std::min(earliestArrival, in.baseTime + SharedData::travelTime(in.distance, shared.highSpeed));
        }
        if (earliestArrival >= freeTime) return;
        for (const RouteSegment& segment : data.routesContainingStop(stop)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            const StopEvent* firstTrip = data.firstTripOfRoute(segment.routeId);
            const StopEvent* lastTrip = data.lastTripOfRoute(segment.routeId);
            if (lastTrip[segment.stopIndex].departureTime < earliestArrival) continue;
            const size_t numberOfTrips = (lastTrip - firstTrip) / tripSize + 1;
            size_t low = 0;
            size_t high = numberOfTrips - 1;
            while (low < high) {
                const size_t mid = (low + high) / 2;
                if (firstTrip[mid * tripSize + segment.stopIndex].departureTime >= earliestArrival) {
                    high = mid;
                } else {
                    low = mid + 1;
                }
            }
            const StopId* stops = data.stopArrayOfRoute(segment.routeId);
            double previousSpeed = shared.highSpeed;
            for (size_t k = low; k < numberOfTrips; k++) {
                const StopEvent* trip = firstTrip + k * tripSize;
                const int departureTime = trip[segment.stopIndex].departureTime;
                if (freeTime <= departureTime) break; //boardable without a transfer: no candidate for this or any later trip
                //Minimum speed at which this trip is caught, and the edge that catches it first.
                double minSpeed = 1e30;
                Edge bestEdge = noEdge;
                for (const Incoming& in : front) {
                    const int slack = departureTime - in.baseTime;
                    if (slack < 0 || (slack == 0 && in.distance > 0)) continue;
                    const double speed = (in.distance == 0) ? 0 : (in.distance * 3.6 / slack);
                    if (speed < minSpeed) {
                        minSpeed = speed;
                        bestEdge = in.edge;
                    }
                }
                if (bestEdge == noEdge || minSpeed > shared.highSpeed) continue;
                const double lowSpeed = std::max(minSpeed, shared.lowSpeed);
                const double highSpeed = std::max(lowSpeed, previousSpeed);
                numberOfCandidates++;
                //Test the candidate separately between consecutive witness speeds: witnesses walk at the
                //lower end of each piece, the candidate at the upper end. Only surviving pieces are kept.
                double pieceLow = lowSpeed;
                for (size_t g = 1; g <= numberOfGridSpeeds && pieceLow < highSpeed; g++) {
                    const double boundary = (g < numberOfGridSpeeds) ? shared.gridSpeeds[g] : highSpeed;
                    if (boundary <= pieceLow) continue;
                    const double pieceHigh = std::min(boundary, highSpeed);
                    const uint64_t mask = shared.binMask(pieceLow, pieceHigh);
                    const bool known = (result.minSpeed[bestEdge] <= pieceLow) && (result.maxSpeed[bestEdge] >= pieceHigh) && ((result.bins[bestEdge] & mask) == mask);
                    if (!known && candidateSurvives(stops, trip, segment.stopIndex, tripSize, pieceLow, pieceHigh)) {
                        numberOfSurvivors++;
                        result.add(bestEdge, pieceLow, pieceHigh, mask);
                    }
                    pieceLow = pieceHigh;
                }
                if (lowSpeed == highSpeed) {
                    const uint64_t mask = shared.binMask(lowSpeed, highSpeed);
                    if (candidateSurvives(stops, trip, segment.stopIndex, tripSize, lowSpeed, highSpeed)) result.add(bestEdge, lowSpeed, highSpeed, mask);
                }
                previousSpeed = minSpeed;
                if (minSpeed <= shared.lowSpeed) break; //later trips are never the earliest catchable one inside the speed range
            }
        }
    }

    inline bool candidateSurvives(const StopId* stops, const StopEvent* trip, const size_t boardIndex, const size_t tripSize, const double lowSpeed, const double highSpeed) const noexcept {
        //Witnesses walk at the largest grid speed that is not above the lowest speed of the candidate.
        size_t g = 0;
        while (g + 1 < numberOfGridSpeeds && shared.gridSpeeds[g + 1] <= lowSpeed) g++;
        const double gridSpeed = shared.gridSpeeds[g];
        for (size_t index = boardIndex + 1; index < tripSize; index++) {
            const StopId stop = stops[index];
            const int arrivalTime = trip[index].arrivalTime;
            if (R2[g][stop] != never) {
                const int maxDistance = shared.maxDistance[stop];
                const int slack = SharedData::travelTime(maxDistance, gridSpeed) - SharedData::travelTime(maxDistance, highSpeed) + 1;
                if (arrivalTime > R2[g][stop] + slack) continue;
            }
            if (survives(g, stop, arrivalTime, highSpeed)) return true;
        }
        return false;
    }

    //Unbeaten in some end state: strictly earlier than every journey with <= 1 trip,
    //no later than every journey with 2 trips.
    inline bool survives(const size_t g, const StopId stop, const int baseTime, const double speed) const noexcept {
        if (baseTime < T1[g][stop] && baseTime <= best2[g][stop]) return true;
        const double factor = 3.6 / speed;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            const int arrivalTime = baseTime + int(std::ceil(shared.distance[edge] * factor - 1e-9));
            if (arrivalTime < T1[g][to] && arrivalTime <= best2[g][to]) return true;
        }
        return false;
    }

private:
    const Data& data;
    const SharedData& shared;
    Result& result;
    const size_t numberOfGridSpeeds;
    StopId sourceStop;

    std::vector<int> R1;                 //earliest trip arrival, 1 trip
    std::vector<std::vector<int>> T1;    //per grid speed: pessimistic earliest boardable time, <= 1 trip
    std::vector<std::vector<int>> R2;    //per grid speed: pessimistic earliest trip arrival, <= 2 trips
    std::vector<std::vector<int>> best2; //per grid speed: pessimistic earliest end state T, <= 2 trips
    std::vector<bool> isTouched;
    std::vector<StopId> touched;
    std::vector<Incoming> incoming;
    std::vector<Incoming> front;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
    size_t numberOfCandidates = 0;
    size_t numberOfSurvivors = 0;
};

}
