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

// One-hop (bounded-radius), state-aware variant of the event-to-event ULTRA
// shortcut search (see ShortcutSearch.h), as a transfer generation phase for
// Trip-Based Routing on non-transitive footpaths.
//
// Like the ULTRA search, this is a two-round rRAPTOR from every source stop:
// departure times are processed in decreasing order, labels of later departures
// are kept (self-pruning), every label has a single canonical parent, and a
// candidate of the current iteration replaces an equal label of a previous one.
//
// Differences to the ULTRA search:
//   1. Transfers are single edges of the footpath graph with travel time
//      <= maxTransferTravelTime. The Dijkstra phases become one-edge relaxations.
//   2. Journeys start by boarding a trip at the source stop: there are no
//      initial transfers, since nothing is known about how the source was reached.
//   3. Arrivals by trip and arrivals by footpath are kept in separate labels:
//        R(v): reached by a TRIP     -> may board the next trip OR walk one edge
//        T(v): reached by a FOOTPATH -> may ONLY board the next trip (or end there)
//      An arrival by footpath never dominates an arrival by trip, because the
//      latter may continue with a footpath and the former may not.
//   4. A candidate (trip, transfer, trip) arriving at z is kept iff there is an
//      end state T(w), w == z or one edge away, in which it is strictly earlier
//      than every journey with <= 1 trip and no later than every journey with
//      2 trips.
//
// All journeys with 2 trips are candidates, including those that change trips
// at the same stop (Trip-Based needs these transfers explicitly).
//
// The footpath graph of the RAPTOR data must have its edges sorted by travel time.
class FILTRAShortcutSearch {

private:
    struct Label {
        int arrivalTime = never;
        u_int32_t timestamp = 0;
    };

    struct DepartureLabel {
        DepartureLabel(const RouteId routeId = noRouteId, const StopIndex stopIndex = noStopIndex, const int departureTime = never) : route(routeId, stopIndex), departureTime(departureTime) {}
        RAPTOR::RouteSegment route;
        int departureTime;
        inline bool operator<(const DepartureLabel& other) const noexcept {
            return (departureTime > other.departureTime) || ((departureTime == other.departureTime) && (route < other.route));
        }
    };

public:
    FILTRAShortcutSearch(const RAPTOR::Data& data, const int maxTransferTravelTime = INFTY) :
        data(data),
        maxTransferTravelTime(maxTransferTravelTime),
        sourceStop(noStop),
        sourceDepartureTime(never),
        routesServingUpdatedStops(data.numberOfRoutes()),
        stopsUpdatedByRoute(data.numberOfStops()),
        stopsUpdatedByTransfer(data.numberOfStops()),
        timestamp(0) {
        Assert(data.hasImplicitBufferTimes(), "Shortcut search requires implicit departure buffer times!");
    }

    // Appends the transfers found from this source to the shortcut list (with duplicates).
    inline void run(const StopId source, std::vector<Shortcut>& shortcutList) noexcept {
        Assert(data.isStop(source), "source (" << source << ") is not a stop!");
        sourceStop = source;
        shortcuts = &shortcutList;
        clear();
        std::vector<DepartureLabel> departureLabels;
        for (const RAPTOR::RouteSegment& segment : data.routesContainingStop(source)) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            if (segment.stopIndex + 1 == tripSize) continue;
            for (const RAPTOR::StopEvent* trip = data.firstTripOfRoute(segment.routeId); trip <= data.lastTripOfRoute(segment.routeId); trip += tripSize) {
                departureLabels.emplace_back(segment.routeId, segment.stopIndex, trip[segment.stopIndex].departureTime);
            }
        }
        std::sort(departureLabels.begin(), departureLabels.end());
        size_t i = 0;
        while (i < departureLabels.size()) {
            const int departureTime = departureLabels[i].departureTime;
            departureRoutes.clear();
            for (; i < departureLabels.size() && departureLabels[i].departureTime == departureTime; i++) {
                if (!departureRoutes.empty() && !(departureRoutes.back() < departureLabels[i].route)) continue;
                departureRoutes.emplace_back(departureLabels[i].route);
            }
            runForDepartureTime(departureTime);
        }
    }

    inline size_t getNumberOfDepartures() const noexcept {return numberOfDepartures;}

private:
    inline void clear() noexcept {
        std::vector<Label>(data.numberOfStops()).swap(oneTripRouteLabels);
        std::vector<Label>(data.numberOfStops()).swap(oneTripTransferLabels);
        std::vector<Label>(data.numberOfStops()).swap(twoTripsRouteLabels);
        std::vector<int>(data.numberOfStops(), never).swap(twoTripsEndLabels);
        std::vector<StopEventId>(data.numberOfStops(), noStopEvent).swap(oneTripRouteEvent);
        std::vector<StopEventId>(data.numberOfStops(), noStopEvent).swap(oneTripTransferParent);
        std::vector<int>(data.numberOfStops(), 0).swap(oneTripTransferTime);
        std::vector<StopId>(data.numberOfStops(), noStop).swap(twoTripsRouteParent);
        std::vector<StopEventId>(data.numberOfStops(), noStopEvent).swap(twoTripsRouteParentEvent);
        routesServingUpdatedStops.clear();
        stopsUpdatedByRoute.clear();
        stopsUpdatedByTransfer.clear();
        timestamp = 0;
    }

    inline void runForDepartureTime(const int departureTime) noexcept {
        numberOfDepartures++;
        timestamp++;
        routesServingUpdatedStops.clear();
        stopsUpdatedByRoute.clear();
        stopsUpdatedByTransfer.clear();

        //Start state: T(source) @ departureTime with zero trips. No initial transfers.
        sourceDepartureTime = departureTime;
        oneTripTransferLabels[sourceStop].arrivalTime = departureTime;
        oneTripTransferLabels[sourceStop].timestamp = timestamp;
        oneTripTransferParent[sourceStop] = noStopEvent;

        scanRoutes1();
        relaxIntermediateTransfers();
        collectRoutes2();
        scanRoutes2();
        relaxFinalTransfers();
    }

    inline StopEventId eventId(const RAPTOR::StopEvent* event) const noexcept {
        return StopEventId(event - &(data.stopEvents[0]));
    }

    //Round 1: only the trips departing from the source exactly at the current
    //departure time are new. Later trips were scanned in previous iterations.
    inline void scanRoutes1() noexcept {
        for (const RAPTOR::RouteSegment& segment : departureRoutes) {
            const size_t tripSize = data.numberOfStopsInRoute(segment.routeId);
            const StopId* stops = data.stopArrayOfRoute(segment.routeId);
            const RAPTOR::StopEvent* trip = data.firstTripOfRoute(segment.routeId);
            while (trip[segment.stopIndex].departureTime < sourceDepartureTime) trip += tripSize;
            Assert(trip[segment.stopIndex].departureTime == sourceDepartureTime, "No trip departs at the departure time!");
            for (size_t i = segment.stopIndex + 1; i < tripSize; i++) {
                const StopId stop = stops[i];
                const int newArrivalTime = trip[i].arrivalTime;
                if (newArrivalTime < oneTripRouteLabels[stop].arrivalTime) {
                    arrivalByRoute1(stop, newArrivalTime, eventId(trip + i));
                }
                //Candidates may dominate equivalent labels from previous iterations
                else if (newArrivalTime == oneTripRouteLabels[stop].arrivalTime && oneTripRouteLabels[stop].timestamp != timestamp) {
                    arrivalByRoute1(stop, newArrivalTime, eventId(trip + i));
                }
            }
        }
    }

    inline void arrivalByRoute1(const StopId stop, const int arrivalTime, const StopEventId arrivalStopEvent) noexcept {
        oneTripRouteLabels[stop].arrivalTime = arrivalTime;
        oneTripRouteLabels[stop].timestamp = timestamp;
        oneTripRouteEvent[stop] = arrivalStopEvent;
        if (twoTripsRouteLabels[stop].arrivalTime > arrivalTime) {
            //A journey with one trip is a witness for journeys with two trips.
            twoTripsRouteLabels[stop].arrivalTime = arrivalTime;
            twoTripsRouteLabels[stop].timestamp = timestamp;
            twoTripsRouteParent[stop] = noStop;
        }
        stopsUpdatedByRoute.insert(stop);
    }

    //Intermediate transfers: the empty transfer, or one edge from a trip arrival.
    inline void relaxIntermediateTransfers() noexcept {
        for (const StopId stop : stopsUpdatedByRoute) {
            if (stop == sourceStop) continue;
            arrivalByTransfer1(stop, oneTripRouteLabels[stop].arrivalTime, oneTripRouteEvent[stop], 0);
        }
        for (const StopId stop : stopsUpdatedByRoute) {
            const int baseTime = oneTripRouteLabels[stop].arrivalTime;
            const StopEventId parentEvent = oneTripRouteEvent[stop];
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to) || to == stop || to == sourceStop) continue;
                arrivalByTransfer1(StopId(to), baseTime + travelTime, parentEvent, travelTime);
            }
        }
        stopsUpdatedByRoute.clear();
    }

    inline void arrivalByTransfer1(const StopId stop, const int arrivalTime, const StopEventId parentEvent, const int travelTime) noexcept {
        Label& label = oneTripTransferLabels[stop];
        if (arrivalTime > label.arrivalTime) return;
        //Candidates may dominate equivalent labels from previous iterations.
        //Among equal labels of the current iteration, prefer the shorter transfer and
        //then the smaller parent event, so that all sources pick the same transfer.
        if (arrivalTime == label.arrivalTime && label.timestamp == timestamp) {
            if (travelTime > oneTripTransferTime[stop]) return;
            if (travelTime == oneTripTransferTime[stop] && parentEvent >= oneTripTransferParent[stop]) return;
        }
        label.arrivalTime = arrivalTime;
        label.timestamp = timestamp;
        oneTripTransferParent[stop] = parentEvent;
        oneTripTransferTime[stop] = travelTime;
        stopsUpdatedByTransfer.insert(stop);
    }

    inline void collectRoutes2() noexcept {
        for (const StopId stop : stopsUpdatedByTransfer) {
            for (const RAPTOR::RouteSegment& route : data.routesContainingStop(stop)) {
                if (route.stopIndex + 1 == data.numberOfStopsInRoute(route.routeId)) continue;
                if (data.lastTripOfRoute(route.routeId)[route.stopIndex].departureTime < oneTripTransferLabels[stop].arrivalTime) continue;
                if (routesServingUpdatedStops.contains(route.routeId)) {
                    routesServingUpdatedStops[route.routeId] = std::min(routesServingUpdatedStops[route.routeId], route.stopIndex);
                } else {
                    routesServingUpdatedStops.insert(route.routeId, route.stopIndex);
                }
            }
        }
        routesServingUpdatedStops.sortKeys();
    }

    inline bool isFromCurrentIteration1(const StopId stop) const noexcept {
        return oneTripTransferLabels[stop].timestamp == timestamp;
    }

    inline bool isCandidate2(const StopId parent) const noexcept {
        return oneTripTransferParent[parent] != noStopEvent;
    }

    //Round 2: same scan as in the ULTRA search. Boarding uses T1, arrivals go to R2.
    inline void scanRoutes2() noexcept {
        for (const RouteId route : routesServingUpdatedStops.getKeys()) {
            const StopIndex stopIndex = routesServingUpdatedStops[route];
            RAPTOR::TripIterator tripIterator = data.getTripIterator(route, stopIndex);
            StopIndex parentIndex = stopIndex;
            while (tripIterator.hasFurtherStops()) {
                //Find earliest trip that can be entered
                if (tripIterator.hasEarlierTrip() && (tripIterator.previousDepartureTime() >= oneTripTransferLabels[tripIterator.stop()].arrivalTime)) {
                    do {
                        tripIterator.previousTrip();
                    } while (tripIterator.hasEarlierTrip() && (tripIterator.previousDepartureTime() >= oneTripTransferLabels[tripIterator.stop()].arrivalTime));
                    if (!stopsUpdatedByTransfer.contains(tripIterator.stop())) {
                        //Trip was improved by an arrival that was found during a previous iteration.
                        //We already explored this trip during that iteration.
                        //Fast forward to the next stop that was updated in the current iteration and can enter the current trip.
                        do {
                            tripIterator.nextStop();
                        } while (tripIterator.hasFurtherStops() && ((!stopsUpdatedByTransfer.contains(tripIterator.stop())) || (tripIterator.departureTime() < oneTripTransferLabels[tripIterator.stop()].arrivalTime)));
                        parentIndex = tripIterator.getStopIndex();
                        continue;
                    }
                    parentIndex = tripIterator.getStopIndex();
                }
                //Candidates may dominate equivalent labels from previous iterations
                else if (stopsUpdatedByTransfer.contains(tripIterator.stop()) && !isFromCurrentIteration1(tripIterator.stop(parentIndex)) && isCandidate2(tripIterator.stop()) && tripIterator.departureTime() >= oneTripTransferLabels[tripIterator.stop()].arrivalTime) {
                    parentIndex = tripIterator.getStopIndex();
                }
                //Same trip can also be entered here: board as late as possible, unless that needs a longer transfer.
                else if (stopsUpdatedByTransfer.contains(tripIterator.stop()) && isCandidate2(tripIterator.stop()) && tripIterator.departureTime() >= oneTripTransferLabels[tripIterator.stop()].arrivalTime && oneTripTransferTime[tripIterator.stop()] <= oneTripTransferTime[tripIterator.stop(parentIndex)]) {
                    parentIndex = tripIterator.getStopIndex();
                }
                tripIterator.nextStop();
                const StopId stop = tripIterator.stop();
                const int newArrivalTime = tripIterator.arrivalTime();
                if (newArrivalTime < twoTripsRouteLabels[stop].arrivalTime) {
                    arrivalByRoute2(stop, newArrivalTime, tripIterator.stop(parentIndex), eventId(tripIterator.stopEvent(parentIndex)));
                }
                //Candidates may dominate equivalent labels from previous iterations
                else if (newArrivalTime == twoTripsRouteLabels[stop].arrivalTime && twoTripsRouteLabels[stop].timestamp != timestamp && newArrivalTime < oneTripRouteLabels[stop].arrivalTime) {
                    const StopId parent = tripIterator.stop(parentIndex);
                    if (isCandidate2(parent)) {
                        arrivalByRoute2(stop, newArrivalTime, parent, eventId(tripIterator.stopEvent(parentIndex)));
                    }
                }
            }
        }
        stopsUpdatedByTransfer.clear();
        routesServingUpdatedStops.clear();
    }

    inline void arrivalByRoute2(const StopId stop, const int arrivalTime, const StopId parent, const StopEventId parentStopEvent) noexcept {
        //Mark journey as candidate or witness
        if (isCandidate2(parent)) {
            twoTripsRouteParent[stop] = parent;
            twoTripsRouteParentEvent[stop] = parentStopEvent;
        } else {
            twoTripsRouteParent[stop] = noStop;
        }
        twoTripsRouteLabels[stop].arrivalTime = arrivalTime;
        twoTripsRouteLabels[stop].timestamp = oneTripTransferLabels[parent].timestamp;
        stopsUpdatedByRoute.insert(stop);
    }

    //Final transfers: a candidate survives if it is unbeaten in some end state
    //T(w), where w is its last stop or one edge away from it.
    inline void relaxFinalTransfers() noexcept {
        for (const StopId stop : stopsUpdatedByRoute) {
            const int baseTime = twoTripsRouteLabels[stop].arrivalTime;
            if (baseTime < twoTripsEndLabels[stop]) twoTripsEndLabels[stop] = baseTime;
            for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
                const int travelTime = data.transferGraph.get(TravelTime, edge);
                if (travelTime > maxTransferTravelTime) break;
                const Vertex to = data.transferGraph.get(ToVertex, edge);
                if (!data.isStop(to)) continue;
                if (baseTime + travelTime < twoTripsEndLabels[to]) twoTripsEndLabels[to] = baseTime + travelTime;
            }
        }
        for (const StopId stop : stopsUpdatedByRoute) {
            const StopId routeParent = twoTripsRouteParent[stop];
            if (routeParent == noStop) continue;
            if (!survives(stop)) continue;
            //No witness dominates this candidate journey => insert shortcut
            shortcuts->emplace_back(oneTripTransferParent[routeParent], twoTripsRouteParentEvent[stop], oneTripTransferTime[routeParent]);
        }
        stopsUpdatedByRoute.clear();
    }

    inline bool unbeaten(const StopId stop, const int arrivalTime) const noexcept {
        return arrivalTime < oneTripTransferLabels[stop].arrivalTime && arrivalTime <= twoTripsEndLabels[stop];
    }

    inline bool survives(const StopId stop) const noexcept {
        const int baseTime = twoTripsRouteLabels[stop].arrivalTime;
        if (unbeaten(stop, baseTime)) return true;
        for (const Edge edge : data.transferGraph.edgesFrom(stop)) {
            const int travelTime = data.transferGraph.get(TravelTime, edge);
            if (travelTime > maxTransferTravelTime) break;
            const Vertex to = data.transferGraph.get(ToVertex, edge);
            if (!data.isStop(to)) continue;
            if (unbeaten(StopId(to), baseTime + travelTime)) return true;
        }
        return false;
    }

private:
    const RAPTOR::Data& data;
    const int maxTransferTravelTime;

    StopId sourceStop;
    int sourceDepartureTime;
    std::vector<RAPTOR::RouteSegment> departureRoutes;
    std::vector<Shortcut>* shortcuts = nullptr;

    std::vector<Label> oneTripRouteLabels;     //R1: earliest arrival by trip, 1 trip
    std::vector<Label> oneTripTransferLabels;  //T1: earliest boardable time, <= 1 trip
    std::vector<Label> twoTripsRouteLabels;    //R2: earliest arrival by trip, <= 2 trips
    std::vector<int> twoTripsEndLabels;        //earliest end state T of a journey with 2 trips

    std::vector<StopEventId> oneTripRouteEvent;        //arrival event of trip 1 realising R1
    std::vector<StopEventId> oneTripTransferParent;    //arrival event of trip 1 from which T1 is reached
    std::vector<int> oneTripTransferTime;              //travel time of the transfer realising T1
    //Only valid for candidates, dummy value for witnesses
    std::vector<StopId> twoTripsRouteParent;
    //Only valid for candidates
    std::vector<StopEventId> twoTripsRouteParentEvent;

    IndexedMap<StopIndex, false, RouteId> routesServingUpdatedStops;
    IndexedSet<false, StopId> stopsUpdatedByRoute;
    IndexedSet<false, StopId> stopsUpdatedByTransfer;

    u_int32_t timestamp;
    size_t numberOfDepartures = 0;
};

}
