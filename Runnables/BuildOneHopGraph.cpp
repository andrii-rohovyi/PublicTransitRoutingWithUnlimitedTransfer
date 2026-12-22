#include <iostream>
#include <string>

#include "DataStructures/Intermediate/Data.h"
#include "DataStructures/RAPTOR/Data.h"
#include "DataStructures/Graph/Graph.h"

// Builds a non-transitive one-hop footpath graph for a given transfer speed.
// Usage: BuildOneHopGraph <full intermediate> <speed km/h | 0> <radius s> <output raptor>
// With a speed > 0 the travel times of the street graph are recomputed for that
// constant speed first (e.g. 15 for cycling); with 0 they are used as stored (walking).
// Then every pair of stops whose shortest travel time is at most the radius gets one edge.
int main(int argc, char** argv) {
    if (argc != 5) { std::cout << "Usage: BuildOneHopGraph <full intermediate> <speed km/h | 0> <radius s> <output raptor>" << std::endl; return 1; }
    const double speed = std::stod(argv[2]);
    const int radius = std::stoi(argv[3]);
    Intermediate::Data inter = Intermediate::Data::FromBinary(argv[1]);
    inter.printInfo();
    if (speed > 0) inter.applySpeed(speed);
    inter.makeDirectTransfers(radius, true);
    RAPTOR::Data data = RAPTOR::Data::FromIntermediate(inter);
    std::cout << "one-hop graph (speed " << speed << " km/h, radius " << radius << " s):" << std::endl;
    Graph::printInfo(data.transferGraph);
    data.serialize(argv[4]);
    return 0;
}
