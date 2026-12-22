#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <chrono>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/RAPTOR/Entities/ArrivalLabel.h"
#include "DataStructures/Queries/Queries.h"
#include "DataStructures/Graph/Graph.h"
#include "Algorithms/RAPTOR/RAPTOR.h"
#include "Algorithms/RAPTOR/ULTRARAPTOR.h"
#include "Algorithms/RAPTOR/InitialTransfers.h"

// Robustness of FILTRA shortcuts against delays.
// Usage: EvalDelayFILTRA <one-hop network> <FILTRA network> <numQueries> <seed> <radius> <profiles> [<scale> ...]
//
// The shortcuts were computed for the scheduled timetable. A delayed timetable is generated and one-hop RAPTOR on
// the full footpath graph is compared with one-hop RAPTOR that uses the shortcuts for intermediate transfers.
// Both run on the delayed timetable, i.e., all delays are known when the query is asked.
//
// Delay model: <profiles> contains the delays of observed trips (one line per trip: the basic GTFS route type and
// the delay in seconds at equidistant relative positions along the trip; see ExtractDelayProfiles.py). Every trip of
// the network receives the profile of a random observed trip of the same route type, multiplied by <scale>
// (default 1). Negative delays are set to 0. Trips do not overtake the next trip of their route, so that the
// routes remain FIFO. Trips of route types without observed trips are not delayed.
struct DelayStatistics {
    size_t trips = 0;
    size_t delayedTrips = 0;
    size_t cappedEvents = 0;
    size_t tripsOver3Min = 0;
    size_t tripsWithoutProfile = 0;
    double totalDelay = 0;
};

struct Delays {
    std::vector<int> arrival;
    std::vector<int> departure;
};

//Empirical delay profiles: for every route type, a list of observed trips, each given by its delay (in seconds)
//at equidistant relative positions along the trip.
using Profiles = std::map<int, std::vector<std::vector<int>>>;

inline Profiles readProfiles(const std::string& fileName) noexcept {
    Profiles profiles;
    std::ifstream in(fileName);
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream stream(line);
        int type;
        if (!(stream >> type)) continue;
        std::vector<int> profile;
        int value;
        while (stream >> value) profile.emplace_back(value);
        if (profile.size() >= 2) profiles[type].emplace_back(profile);
    }
    return profiles;
}

inline int profileDelay(const std::vector<int>& profile, const size_t index, const size_t stops) noexcept {
    if (stops <= 1) return profile.back();
    const double position = double(index) / double(stops - 1) * double(profile.size() - 1);
    const size_t low = std::min(size_t(position), profile.size() - 2);
    const double fraction = position - double(low);
    return int(profile[low] * (1 - fraction) + profile[low + 1] * fraction + 0.5);
}

//Returns the arrival and departure delay of every stop event (same order as data.stopEvents).
//Every trip receives the profile of a random observed trip of the same route type (negative delays are set to 0).
inline Delays generateDelays(const RAPTOR::Data& data, const double scale, const int seed, DelayStatistics& statistics, const Profiles& profiles) noexcept {
    std::mt19937 generator(seed);
    Delays delay;
    delay.arrival.assign(data.numberOfStopEvents(), 0);
    delay.departure.assign(data.numberOfStopEvents(), 0);
    for (const RouteId route : data.routes()) {
        const size_t stops = data.numberOfStopsInRoute(route);
        const size_t trips = data.numberOfTripsInRoute(route);
        const size_t first = data.firstStopEventOfRoute[route];
        const std::vector<std::vector<int>>* pool = nullptr;
        const auto it = profiles.find(data.routeData[route].type);
        if (it != profiles.end() && !it->second.empty()) pool = &(it->second);
        else statistics.tripsWithoutProfile += trips;
        std::vector<std::vector<int>> wanted(trips, std::vector<int>(stops, 0));
        for (size_t t = 0; pool && t < trips; t++) {
            const std::vector<int>& profile = (*pool)[generator() % pool->size()];
            for (size_t i = 0; i < stops; i++) wanted[t][i] = std::max(0, int(profileDelay(profile, i, stops) * scale));
        }
        //Last trip first, so that every trip is capped by the delayed times of its successor.
        for (size_t t = trips; t-- > 0;) {
            statistics.trips++;
            const int maxDelay = *std::max_element(wanted[t].begin(), wanted[t].end());
            if (maxDelay == 0) continue;
            statistics.delayedTrips++;
            statistics.totalDelay += maxDelay;
            if (maxDelay >= 180) statistics.tripsOver3Min++;
            int previousArrival = -INFTY, previousDeparture = -INFTY;
            for (size_t i = 0; i < stops; i++) {
                const size_t event = first + t * stops + i;
                int arrival = data.stopEvents[event].arrivalTime + wanted[t][i];
                int departure = data.stopEvents[event].departureTime + wanted[t][i];
                if (t + 1 < trips) {
                    const size_t next = event + stops;
                    const int nextArrival = data.stopEvents[next].arrivalTime + delay.arrival[next];
                    const int nextDeparture = data.stopEvents[next].departureTime + delay.departure[next];
                    if (nextArrival < arrival || nextDeparture < departure) statistics.cappedEvents++;
                    arrival = std::min(arrival, nextArrival);
                    departure = std::min(departure, nextDeparture);
                }
                //Delays may shrink along a trip (profiles); times must not decrease and must not be earlier than scheduled.
                arrival = std::max({arrival, previousDeparture, data.stopEvents[event].arrivalTime});
                departure = std::max({departure, arrival, data.stopEvents[event].departureTime});
                delay.arrival[event] = arrival - data.stopEvents[event].arrivalTime;
                delay.departure[event] = departure - data.stopEvents[event].departureTime;
                previousArrival = arrival;
                previousDeparture = departure;
            }
        }
    }
    return delay;
}

inline int earliestArrival(const std::vector<RAPTOR::ArrivalLabel>& labels) noexcept {
    int result = INFTY;
    for (const RAPTOR::ArrivalLabel& label : labels) result = std::min(result, label.arrivalTime);
    return result;
}

int main(int argc, char** argv) {
    if (argc < 7) { std::cout << "Usage: EvalDelayFILTRA <one-hop network> <FILTRA network> <numQueries> <seed> <radius> <profiles> [<scale> ...]" << std::endl; return 1; }
    const RAPTOR::Data scheduledFull = RAPTOR::Data::FromBinary(argv[1]);
    const RAPTOR::Data scheduledShortcuts = RAPTOR::Data::FromBinary(argv[2]);
    if (scheduledFull.numberOfStopEvents() != scheduledShortcuts.numberOfStopEvents()) { std::cout << "The two networks have different timetables!" << std::endl; return 1; }
    const size_t n = std::stoul(argv[3]);
    const int seed = std::stoi(argv[4]);
    const int radius = std::stoi(argv[5]);
    const std::vector<StopQuery> queries = generateRandomStopQueries(scheduledFull.numberOfStops(), n);
    std::cout << "stops: " << scheduledFull.numberOfStops() << "  footpaths: " << scheduledFull.transferGraph.numEdges() << "  shortcuts: " << scheduledShortcuts.transferGraph.numEdges() << std::endl;

    const Profiles profiles = readProfiles(argv[6]);
    size_t numberOfProfiles = 0;
    for (const auto& [type, list] : profiles) numberOfProfiles += list.size();
    std::cout << "delay profiles: " << numberOfProfiles << " observed trips, " << profiles.size() << " route types" << std::endl;
    if (numberOfProfiles == 0) { std::cout << "No delay profiles found!" << std::endl; return 1; }

    for (int a = 7; a < std::max(argc, 8); a++) {
        const double scale = (a < argc) ? std::stod(argv[a]) : 1;
        DelayStatistics statistics;
        const Delays delay = generateDelays(scheduledFull, scale, seed, statistics, profiles);
        RAPTOR::Data in = scheduledFull;
        RAPTOR::Data sc = scheduledShortcuts;
        size_t unordered = 0;
        for (size_t e = 0; e < delay.arrival.size(); e++) {
            in.stopEvents[e].arrivalTime += delay.arrival[e];
            in.stopEvents[e].departureTime += delay.departure[e];
            sc.stopEvents[e].arrivalTime += delay.arrival[e];
            sc.stopEvents[e].departureTime += delay.departure[e];
        }
        //Check that the routes are still FIFO.
        for (const RouteId route : in.routes()) {
            const size_t stops = in.numberOfStopsInRoute(route);
            const size_t trips = in.numberOfTripsInRoute(route);
            const size_t first = in.firstStopEventOfRoute[route];
            for (size_t t = 0; t + 1 < trips; t++) {
                for (size_t i = 0; i < stops; i++) {
                    const size_t event = first + t * stops + i;
                    if (in.stopEvents[event].arrivalTime > in.stopEvents[event + stops].arrivalTime || in.stopEvents[event].departureTime > in.stopEvents[event + stops].departureTime) unordered++;
                }
            }
            //Times along a trip must not decrease.
            for (size_t t = 0; t < trips; t++) {
                for (size_t i = 0; i < stops; i++) {
                    const size_t event = first + t * stops + i;
                    if (in.stopEvents[event].arrivalTime > in.stopEvents[event].departureTime) unordered++;
                    if (i + 1 < stops && in.stopEvents[event].departureTime > in.stopEvents[event + 1].arrivalTime) unordered++;
                }
            }
        }
        //With EXPORT_DELAYED=<file>, the delayed network is written, e.g., to recompute the shortcuts for it.
        if (const char* exportFile = std::getenv("EXPORT_DELAYED")) in.serialize(exportFile);
        in.useImplicitDepartureBufferTimes();
        in.sortTransferGraphEdgesByTravelTime();
        sc.useImplicitDepartureBufferTimes();
        sc.sortTransferGraphEdgesByTravelTime();

        RAPTOR::RAPTOR<true, RAPTOR::AggregateProfiler, false> reference(in);
        RAPTOR::ULTRARAPTOR<RAPTOR::AggregateProfiler, false, RAPTOR::TransitiveInitialTransfers, true> filtra(sc, in.transferGraph, in.transferGraph);
        size_t identical = 0, worseEarliest = 0, unreached = 0, reachable = 0;
        double totalLoss = 0;
        int maxLoss = 0;
        std::vector<int> losses;
        for (const StopQuery& q : queries) {
            reference.run(q.source, q.departureTime, q.target, INFTY, radius);
            filtra.run(Vertex(q.source), q.departureTime, Vertex(q.target), INFTY, radius);
            const std::vector<RAPTOR::ArrivalLabel> x = reference.getArrivals();
            const std::vector<RAPTOR::ArrivalLabel> y = filtra.getArrivals();
            if (!x.empty()) reachable++;
            if (x == y) { identical++; continue; }
            const int ex = earliestArrival(x);
            const int ey = earliestArrival(y);
            if (ey >= INFTY && ex < INFTY) { unreached++; continue; }
            if (ey > ex) {
                worseEarliest++;
                totalLoss += ey - ex;
                maxLoss = std::max(maxLoss, ey - ex);
                losses.emplace_back(ey - ex);
            }
        }
        std::sort(losses.begin(), losses.end());
        std::cout << "delay scale " << scale << ": delayed trips " << statistics.delayedTrips << "/" << statistics.trips
                  << "  mean delay of delayed trips [s] " << (statistics.delayedTrips ? statistics.totalDelay / statistics.delayedTrips : 0)
                  << "  trips delayed >= 3 min " << statistics.tripsOver3Min << "  trips without profile " << statistics.tripsWithoutProfile << "  capped events " << statistics.cappedEvents << "  order violations " << unordered << std::endl;
        std::cout << "   queries " << n << " (reachable " << reachable << ")  identical Pareto sets " << identical << " (" << 100.0 * identical / n << "%)"
                  << "  different " << n - identical << "  later earliest arrival " << worseEarliest << " (" << 100.0 * worseEarliest / n << "%)"
                  << "  target lost " << unreached << std::endl;
        std::cout << "   loss of earliest arrival [s]: mean over affected " << (worseEarliest ? totalLoss / worseEarliest : 0)
                  << "  median " << (losses.empty() ? 0 : losses[losses.size() / 2]) << "  max " << maxLoss
                  << "  mean over all queries " << totalLoss / n << std::endl;
    }
    return 0;
}
