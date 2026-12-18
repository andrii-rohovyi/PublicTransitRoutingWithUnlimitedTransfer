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

#include "SpeedRangeShortcutSearch.h"

namespace RAPTOR::FILTRA {

// One-hop shortcut search for a whole range of transfer speeds that treats the speed as a
// second criterion, in the style of McRAPTOR.
//
// We use the slowness sigma = 1 / speed, so that the travel time of an edge is ceil(distance * sigma).
// Once a trip has been boarded, arrival times do not depend on the speed any more: the speed only
// decides whether the trip is caught. A journey "trip, footpath x -> y, trip k" is therefore
// described by two numbers: its arrival time (from the timetable) and the largest slowness at
// which it still catches trip k, sigma_k = (departure_k(y) - R1(x)) / distance.
//
//   round 1   board any trip at b departing >= D (independent of the speed)        -> R1
//   round 2   every stop gets a Pareto set of labels (arrival time, max slowness):
//             earlier arrival and larger slowness are better.                         -> bags
//   candidates  trip k is the first trip caught at y exactly for sigma in (sigma_(k-1), sigma_k].
//   pruning   a candidate and a witness are compared at the SAME slowness:
//             - arrivals by trip: via the bags (exact);
//             - end state T(z), z a stop of the second trip: all witnesses are exact, and the
//               candidate is unbeaten exactly for sigma above a threshold;
//             - end state T(u) one edge away from z: only for the speeds that are still open after
//               the step above; witnesses with a final footpath are evaluated at grid speeds
//               (pessimistically), as in SpeedRangeShortcutSearch.
//
// The result has the same format as the one of SpeedRangeShortcutSearch.
class SpeedParetoShortcutSearch {

public:
    using SharedData = SpeedRangeShortcutSearch::SharedData;
    using Result = SpeedRangeShortcutSearch::Result;

    struct ReverseGraph {
        ReverseGraph(const Data& data) : firstIn(data.numberOfStops() + 1, 0) {
            std::vector<size_t> degree(data.numberOfStops(), 0);
            for (StopId from(0); from < data.numberOfStops(); from++) {
                for (const Edge edge : data.transferGraph.edgesFrom(from)) {
                    const Vertex to = data.transferGraph.get(ToVertex, edge);
                    if (!data.isStop(to) || to == from) continue;
                    degree[to]++;
                }
            }
            for (size_t i = 0; i < degree.size(); i++) firstIn[i + 1] = firstIn[i] + degree[i];
            from.resize(firstIn.back());
            distance.resize(firstIn.back());
            std::vector<size_t> next(firstIn.begin(), firstIn.end() - 1);
            for (StopId tail(0); tail < data.numberOfStops(); tail++) {
                for (const Edge edge : data.transferGraph.edgesFrom(tail)) {
                    const Vertex to = data.transferGraph.get(ToVertex, edge);
                    if (!data.isStop(to) || to == tail) continue;
                    from[next[to]] = tail;
                    distance[next[to]] = data.transferGraph.get(TravelTime, edge);
                    next[to]++;
                }
            }
        }

        std::vector<size_t> firstIn;
        std::vector<StopId> from;
        std::vector<int> distance;
    };

private:
    inline static constexpr double Infinite = 1e30;
    inline static constexpr double Epsilon = 1e-9;

    struct Incoming {
        StopId stop;
        int baseTime;
        int distance;
        Edge edge;
    };

    struct Label {
        int arrivalTime;
        double slowness; //reachable at this time for every slowness <= this value
    };

    struct Boarding {
        size_t trip;
        double slowness;
    };

    struct Candidate {
        RouteId route;
        StopIndex stopIndex;
        size_t trip;
        Edge edge;
        double low;  //slowness interval (low, high]
        double high;
    };

public:
    SpeedParetoShortcutSearch(const Data& data, const SharedData& shared, const ReverseGraph& reverse, Result& result) :
        data(data),
        shared(shared),
        reverse(reverse),
        result(result),
        numberOfGridSpeeds(shared.gridSpeeds.size()),
        minSlowness(3.6 / shared.highSpeed),
        maxSlowness(3.6 / shared.lowSpeed),
        sourceStop(noStop),
        sourceDepartureTime(never),
        R1(data.numberOfStops(), never),
        earliest(data.numberOfStops(), never),
        frontBegin(data.numberOfStops(), 0),
        frontEnd(data.numberOfStops(), 0),
        bags(data.numberOfStops()),
        T1(numberOfGridSpeeds, std::vector<int>(data.numberOfStops(), never)),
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
    inline size_t getNumberOfExactSurvivors() const noexcept {return numberOfExactSurvivors;}
    inline size_t getNumberOfOpenCandidates() const noexcept {return numberOfOpenCandidates;}
    inline size_t getNumberOfGridSurvivors() const noexcept {return numberOfGridSurvivors;}

private:
    inline void touch(const StopId stop) noexcept {
        if (isTouched[stop]) return;
        isTouched[stop] = true;
        touched.emplace_back(stop);
    }

    inline void reset() noexcept {
        for (const StopId stop : touched) {
            R1[stop] = never;
            earliest[stop] = never;
            frontBegin[stop] = 0;
            frontEnd[stop] = 0;
            bags[stop].clear();
            for (size_t g = 0; g < numberOfGridSpeeds; g++) {
                T1[g][stop] = never;
                best2[g][stop] = never;
            }
            isTouched[stop] = false;
        }
        touched.clear();
        incoming.clear();
        fronts.clear();
        candidates.clear();
        routesServingUpdatedStops.clear();
        stopsReachedByRoute1.clear();
        stopsToBoard2.clear();
        stopsReachedByRoute2.clear();
        hasGridWitnesses = false;
    }

    inline void runForDepartureTime(const int departureTime) noexcept {
        numberOfDepartures++;
        reset();
        sourceDepartureTime = departureTime;
        touch(sourceStop);

        //Round 1 does not depend on the transfer speed.
        collectRoutes(sourceStop, departureTime);
        scanFirstRound(departureTime);

        //Intermediate transfers: per stop, the edges that are not dominated in (trip arrival at the tail, distance).
        for (const StopId stop : stopsReachedByRoute1) {
            earliest[stop] = R1[stop];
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
                stopsToBoard2.insert(toStop);
                incoming.emplace_back(Incoming{toStop, baseTime, shared.distance[edge], edge});
            }
        }
        if (incoming.empty()) return;
        std::sort(incoming.begin(), incoming.end(), [](const Incoming& a, const Incoming& b) {
            return std::tie(a.stop, a.baseTime, a.distance) < std::tie(b.stop, b.baseTime, b.distance);
        });
        for (size_t begin = 0; begin < incoming.size();) {
            const StopId stop = incoming[begin].stop;
            frontBegin[stop] = fronts.size();
            int minDistance = intMax;
            size_t end = begin;
            for (; end < incoming.size() && incoming[end].stop == stop; end++) {
                if (incoming[end].distance >= minDistance) continue;
                minDistance = incoming[end].distance;
                fronts.emplace_back(incoming[end]);
                earliest[stop] = std::min(earliest[stop], incoming[end].baseTime + SharedData::travelTime(incoming[end].distance, shared.highSpeed));
            }
            frontEnd[stop] = fronts.size();
            begin = end;
        }

        //Round 2 with labels (arrival time, maximum slowness).
        routesServingUpdatedStops.clear();
        for (const StopId stop : stopsToBoard2) {
            collectRoutes(stop, earliest[stop]);
        }
        scanSecondRound();

        for (const Candidate& candidate : candidates) {
            evaluate(candidate);
        }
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

    inline void scanFirstRound(const int departureTime) noexcept {
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            StopIndex stopIndex = routesServingUpdatedStops[route];
            const size_t tripSize = data.numberOfStopsInRoute(route);
            const StopId* stops = data.stopArrayOfRoute(route);
            const StopEvent* firstTrip = data.firstTripOfRoute(route);
            const StopEvent* trip = data.lastTripOfRoute(route);
            StopId stop = stops[stopIndex];
            bool boarded = false;
            while (stopIndex < tripSize - 1) {
                if (stop == sourceStop) {
                    if (boarded || trip[stopIndex].departureTime >= departureTime) {
                        boarded = true;
                        while ((trip > firstTrip) && ((trip - tripSize + stopIndex)->departureTime >= departureTime)) {
                            trip -= tripSize;
                        }
                    }
                }
                stopIndex++;
                stop = stops[stopIndex];
                if (!boarded) continue;
                const int arrivalTime = trip[stopIndex].arrivalTime;
                if (arrivalTime < R1[stop]) {
                    touch(stop);
                    R1[stop] = arrivalTime;
                    stopsReachedByRoute1.insert(stop);
                }
            }
        }
    }

    //Largest slowness at which a walk into the stop arrives by the given time, and the edge that achieves it.
    inline double walkSlowness(const StopId stop, const int time, Edge& bestEdge) const noexcept {
        double best = -1;
        for (size_t i = frontBegin[stop]; i < frontEnd[stop]; i++) {
            const Incoming& in = fronts[i];
            const int slack = time - in.baseTime;
            if (slack < 0) break; //fronts are sorted by base time
            const double slowness = (in.distance == 0) ? Infinite : (double(slack) / in.distance);
            if (slowness > best) {
                best = slowness;
                bestEdge = in.edge;
            }
        }
        return best;
    }

    inline void scanSecondRound() noexcept {
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            const size_t tripSize = data.numberOfStopsInRoute(route);
            const StopId* stops = data.stopArrayOfRoute(route);
            const StopEvent* firstTrip = data.firstTripOfRoute(route);
            const size_t numberOfTrips = (data.lastTripOfRoute(route) - firstTrip) / tripSize + 1;
            active.clear();
            for (size_t stopIndex = routesServingUpdatedStops[route]; stopIndex < tripSize; stopIndex++) {
                const StopId stop = stops[stopIndex];
                if (!active.empty()) {
                    arrivals.clear();
                    for (const Boarding& boarding : active) {
                        arrivals.emplace_back(Label{firstTrip[boarding.trip * tripSize + stopIndex].arrivalTime, boarding.slowness});
                    }
                    mergeIntoBag(stop);
                }
                if (stopIndex + 1 == tripSize || !stopsToBoard2.contains(stop)) continue;

                //Trips that can be boarded here, with the largest slowness at which they are caught.
                boardings.clear();
                const int freeTime = R1[stop];
                const int earliestTime = earliest[stop];
                size_t low = 0;
                size_t high = numberOfTrips;
                while (low < high) {
                    const size_t mid = (low + high) / 2;
                    if (firstTrip[mid * tripSize + stopIndex].departureTime >= earliestTime) {
                        high = mid;
                    } else {
                        low = mid + 1;
                    }
                }
                double previous = minSlowness;
                for (size_t k = low; k < numberOfTrips; k++) {
                    const int departureTime = firstTrip[k * tripSize + stopIndex].departureTime;
                    if (freeTime <= departureTime) {
                        boardings.emplace_back(Boarding{k, Infinite}); //no transfer needed
                        break;
                    }
                    Edge bestEdge = noEdge;
                    const double slowness = walkSlowness(stop, departureTime, bestEdge);
                    if (bestEdge == noEdge || slowness * (1 + Epsilon) < minSlowness) continue;
                    //This trip is the first one caught here exactly for the slownesses in (previous, slowness].
                    //If the same or an earlier trip was boarded at an earlier stop of the route, that journey wins ties.
                    double candidateLow = previous;
                    for (const Boarding& boarding : active) {
                        if (boarding.trip > k) break;
                        candidateLow = std::max(candidateLow, boarding.slowness);
                    }
                    const double candidateHigh = std::min(slowness * (1 + Epsilon), maxSlowness);
                    if (candidateLow < candidateHigh || (candidateLow == minSlowness && candidateHigh >= minSlowness)) {
                        candidates.emplace_back(Candidate{route, StopIndex(stopIndex), k, bestEdge, candidateLow, std::max(candidateHigh, candidateLow)});
                    }
                    boardings.emplace_back(Boarding{k, slowness});
                    previous = std::max(previous, slowness);
                    if (slowness >= maxSlowness) break; //caught at every speed: later trips are never the first one
                }
                if (boardings.empty()) continue;
                mergeBoardings();
            }
        }
    }

    //active and boardings are sorted by trip with increasing slowness; keep the Pareto set of their union.
    inline void mergeBoardings() noexcept {
        merged.clear();
        size_t i = 0;
        size_t j = 0;
        double maxSeen = -1;
        while (i < active.size() || j < boardings.size()) {
            Boarding next;
            if (j == boardings.size() || (i < active.size() && active[i].trip <= boardings[j].trip)) {
                next = active[i++];
                if (j < boardings.size() && boardings[j].trip == next.trip) {
                    next.slowness = std::max(next.slowness, boardings[j].slowness);
                    j++;
                }
            } else {
                next = boardings[j++];
            }
            if (next.slowness <= maxSeen) continue;
            maxSeen = next.slowness;
            merged.emplace_back(next);
        }
        active.swap(merged);
    }

    //arrivals is sorted by arrival time with increasing slowness.
    inline void mergeIntoBag(const StopId stop) noexcept {
        std::vector<Label>& bag = bags[stop];
        if (bag.empty()) {
            touch(stop);
            stopsReachedByRoute2.insert(stop);
            bag = arrivals;
            return;
        }
        mergedLabels.clear();
        size_t i = 0;
        size_t j = 0;
        double maxSeen = -1;
        while (i < bag.size() || j < arrivals.size()) {
            Label next;
            if (j == arrivals.size() || (i < bag.size() && bag[i].arrivalTime <= arrivals[j].arrivalTime)) {
                next = bag[i++];
            } else {
                next = arrivals[j++];
            }
            if (next.slowness <= maxSeen) continue;
            //Equal arrival times: the label with the larger slowness dominates the other one.
            if (!mergedLabels.empty() && mergedLabels.back().arrivalTime == next.arrivalTime) {
                mergedLabels.back().slowness = next.slowness;
            } else {
                mergedLabels.emplace_back(next);
            }
            maxSeen = next.slowness;
        }
        bag.swap(mergedLabels);
    }

    //Earliest arrival by a second trip at the given slowness.
    inline int tripArrival(const StopId stop, const double slowness) const noexcept {
        for (const Label& label : bags[stop]) {
            if (label.slowness >= slowness) return label.arrivalTime;
        }
        return never;
    }

    //Largest slowness at which some two-trip journey arrives by trip strictly before the given time.
    inline double strictlyEarlierSlowness(const StopId stop, const int time) const noexcept {
        double result = -1;
        for (const Label& label : bags[stop]) {
            if (label.arrivalTime >= time) break;
            result = label.slowness;
        }
        return result;
    }

    inline void evaluate(const Candidate& candidate) noexcept {
        numberOfCandidates++;
        const double speedLow = 3.6 / candidate.high;
        const double speedHigh = 3.6 / candidate.low;
        {
            const uint64_t mask = shared.binMask(speedLow, speedHigh);
            if ((result.minSpeed[candidate.edge] <= speedLow) && (result.maxSpeed[candidate.edge] >= speedHigh) && ((result.bins[candidate.edge] & mask) == mask)) return;
        }
        const size_t tripSize = data.numberOfStopsInRoute(candidate.route);
        const StopId* stops = data.stopArrayOfRoute(candidate.route);
        const StopEvent* trip = data.firstTripOfRoute(candidate.route) + candidate.trip * tripSize;

        //End states T(z): unbeaten exactly for the slownesses above a threshold.
        double threshold = Infinite;
        for (size_t index = candidate.stopIndex + 1; index < tripSize && threshold > candidate.low; index++) {
            const StopId stop = stops[index];
            const int arrivalTime = trip[index].arrivalTime;
            if (stop == sourceStop || R1[stop] <= arrivalTime) continue;
            //A second trip that arrives strictly earlier.
            double beaten = strictlyEarlierSlowness(stop, arrivalTime);
            if (beaten >= threshold) continue;
            //One trip and a footpath that arrive no later.
            for (size_t i = frontBegin[stop]; i < frontEnd[stop]; i++) {
                const Incoming& in = fronts[i];
                const int slack = arrivalTime - in.baseTime;
                if (slack < 0) break;
                beaten = std::max(beaten, (in.distance == 0) ? Infinite : (double(slack) / in.distance));
            }
            if (beaten >= threshold) continue;
            //Two trips and a footpath that arrive strictly earlier.
            for (size_t i = reverse.firstIn[stop]; i < reverse.firstIn[stop + 1] && beaten < threshold; i++) {
                const std::vector<Label>& bag = bags[reverse.from[i]];
                if (bag.empty()) continue;
                const int distance = reverse.distance[i];
                for (const Label& label : bag) {
                    const int slack = arrivalTime - 1 - label.arrivalTime;
                    if (slack < 0) break;
                    const double walk = (distance == 0) ? Infinite : (double(slack) / distance);
                    beaten = std::max(beaten, std::min(label.slowness, walk));
                }
            }
            threshold = std::min(threshold, beaten);
        }
        //Witnesses are slightly weakened to be robust against rounding.
        threshold *= (1 - Epsilon);

        if (threshold < candidate.high) {
            const double low = std::max(candidate.low, threshold);
            const double low2 = 3.6 / candidate.high;
            const double high2 = 3.6 / low;
            numberOfExactSurvivors++;
            result.add(candidate.edge, low2, high2, shared.binMask(low2, high2));
        }
        if (threshold <= candidate.low) return;

        //Still open: slownesses in (candidate.low, min(candidate.high, threshold)], i.e. the faster speeds.
        //There the candidate can only survive in an end state T(u) one edge away from a stop of its trip.
        numberOfOpenCandidates++;
        ensureGridWitnesses();
        const double openLow = 3.6 / std::min(candidate.high, threshold);
        const double openHigh = 3.6 / candidate.low;
        double pieceLow = openLow;
        size_t first = 0;
        while (first + 1 < numberOfGridSpeeds && shared.gridSpeeds[first + 1] <= pieceLow) first++;
        for (size_t g = first; g < numberOfGridSpeeds && pieceLow < openHigh; g++) {
            const double boundary = (g + 1 < numberOfGridSpeeds) ? shared.gridSpeeds[g + 1] : openHigh;
            const double pieceHigh = std::min(boundary, openHigh);
            if (pieceHigh <= pieceLow) continue;
            //Witnesses walk at grid speed g (not faster than any speed of the piece), the candidate as fast as allowed.
            double covered = pieceLow;
            for (size_t index = candidate.stopIndex + 1; index < tripSize && covered < pieceHigh; index++) {
                const StopId stop = stops[index];
                const int arrivalTime = trip[index].arrivalTime;
                //The source stop is not skipped here: returning to it by trip allows a footpath that was not allowed at the start.
                if (R1[stop] <= arrivalTime) continue;
                //Only speeds at which no second trip arrives strictly earlier at this stop.
                const double earlier = strictlyEarlierSlowness(stop, arrivalTime) * (1 - Epsilon);
                const double speed = (earlier <= 0) ? pieceHigh : std::min(pieceHigh, 3.6 / earlier);
                if (speed <= covered) continue;
                const double factor = 3.6 / speed;
                for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                    const Vertex to = data.transferGraph.get(ToVertex, edge);
                    if (!data.isStop(to) || to == stop) continue;
                    const int time = arrivalTime + int(std::ceil(shared.distance[edge] * factor - 1e-9));
                    if (time < T1[g][to] && time <= best2[g][to]) {
                        covered = speed;
                        break;
                    }
                }
            }
            if (covered > pieceLow) {
                numberOfGridSurvivors++;
                result.add(candidate.edge, pieceLow, covered, shared.binMask(pieceLow, covered));
            }
            pieceLow = pieceHigh;
        }
    }

    //Pessimistic end states T(u) at the grid speeds, computed only if some candidate needs them.
    inline void ensureGridWitnesses() noexcept {
        if (hasGridWitnesses) return;
        hasGridWitnesses = true;
        for (size_t g = 0; g < numberOfGridSpeeds; g++) {
            std::vector<int>& t1 = T1[g];
            std::vector<int>& best = best2[g];
            const std::vector<int>& slow = shared.slowTime[g];
            const double slowness = 3.6 / shared.gridSpeeds[g];
            t1[sourceStop] = sourceDepartureTime;
            for (const StopId stop : stopsReachedByRoute1) {
                t1[stop] = std::min(t1[stop], R1[stop]);
            }
            for (const Incoming& in : fronts) {
                t1[in.stop] = std::min(t1[in.stop], in.baseTime + slow[in.edge]);
            }
            const auto relax = [&](const StopId stop) {
                const int baseTime = std::min(R1[stop], tripArrival(stop, slowness));
                if (baseTime == never) return;
                best[stop] = std::min(best[stop], baseTime);
                for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                    const Vertex to = data.transferGraph.get(ToVertex, edge);
                    if (!data.isStop(to)) continue;
                    const int arrivalTime = baseTime + slow[edge];
                    if (arrivalTime < best[to]) {
                        touch(StopId(to));
                        best[to] = arrivalTime;
                    }
                }
            };
            for (const StopId stop : stopsReachedByRoute2) relax(stop);
            for (const StopId stop : stopsReachedByRoute1) {
                if (!stopsReachedByRoute2.contains(stop)) relax(stop);
            }
        }
    }

private:
    const Data& data;
    const SharedData& shared;
    const ReverseGraph& reverse;
    Result& result;
    const size_t numberOfGridSpeeds;
    const double minSlowness;
    const double maxSlowness;
    StopId sourceStop;
    int sourceDepartureTime;

    std::vector<int> R1;              //earliest trip arrival, 1 trip
    std::vector<int> earliest;        //earliest boardable time after <= 1 trip at the highest speed
    std::vector<size_t> frontBegin;   //per stop: range of its non-dominated incoming edges in fronts
    std::vector<size_t> frontEnd;
    std::vector<std::vector<Label>> bags; //arrivals by a second trip: (arrival time, maximum slowness)
    std::vector<std::vector<int>> T1;    //per grid speed: pessimistic earliest boardable time, <= 1 trip
    std::vector<std::vector<int>> best2; //per grid speed: pessimistic earliest end state T, <= 2 trips
    bool hasGridWitnesses = false;
    std::vector<bool> isTouched;
    std::vector<StopId> touched;
    std::vector<Incoming> incoming;
    std::vector<Incoming> fronts;
    std::vector<Candidate> candidates;
    std::vector<Boarding> active;
    std::vector<Boarding> boardings;
    std::vector<Boarding> merged;
    std::vector<Label> arrivals;
    std::vector<Label> mergedLabels;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsReachedByRoute1;
    IndexedSet<false, StopId> stopsToBoard2;
    IndexedSet<false, StopId> stopsReachedByRoute2;

    size_t numberOfDepartures = 0;
    size_t numberOfCandidates = 0;
    size_t numberOfExactSurvivors = 0;
    size_t numberOfOpenCandidates = 0;
    size_t numberOfGridSurvivors = 0;
};

}
