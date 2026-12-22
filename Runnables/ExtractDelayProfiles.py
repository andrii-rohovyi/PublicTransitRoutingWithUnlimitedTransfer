# Extracts empirical delay profiles from one day of archived GTFS-RT snapshots.
# Usage: brotli -dc <day>.tar.br | python3 -I ExtractDelayProfiles.py <static gtfs zip> <output profiles> <sample modulus>
# For a sample of the trips, the latest reported delay of every stop is kept. Every trip becomes one line:
#   <basic GTFS route type> <delay at 11 equidistant relative positions along the trip, in seconds>
import csv, io, sys, tarfile, zipfile, zlib, collections
from google.transit import gtfs_realtime_pb2

static_zip, output, modulus = sys.argv[1], sys.argv[2], int(sys.argv[3])
POINTS = 11

def basic_type(t):
    t = int(t)
    if t < 100: return t
    if 100 <= t < 200: return 2
    if 200 <= t < 300: return 3
    if 400 <= t < 500: return 1
    if 700 <= t < 900: return 3
    if 900 <= t < 1000: return 0
    if 1000 <= t < 1100 or 1200 <= t < 1300: return 4
    if 1300 <= t < 1400: return 6
    if 1400 <= t < 1500: return 7
    return 3

trips = {}      # (trip_id, start_date) -> {stop_sequence: (snapshot name, delay)}
route_of = {}   # trip_id -> route_id reported by the feed
snapshots = 0
entities = 0
cancelled = set()
seen = set()
tar = tarfile.open(fileobj=sys.stdin.buffer, mode='r|')
for member in tar:
    if not member.isfile(): continue
    data = tar.extractfile(member).read()
    feed = gtfs_realtime_pb2.FeedMessage()
    try:
        feed.ParseFromString(data)
    except Exception:
        continue
    snapshots += 1
    name = member.name
    for entity in feed.entity:
        if not entity.HasField('trip_update'): continue
        update = entity.trip_update
        trip_id = update.trip.trip_id
        if zlib.crc32(trip_id.encode()) % modulus != 0: continue
        entities += 1
        key = (trip_id, update.trip.start_date)
        seen.add(key)
        if update.trip.schedule_relationship == gtfs_realtime_pb2.TripDescriptor.CANCELED:
            cancelled.add(key)
            continue
        if update.trip.route_id: route_of[trip_id] = update.trip.route_id
        stops = trips.setdefault(key, {})
        for i, stu in enumerate(update.stop_time_update):
            if stu.schedule_relationship != gtfs_realtime_pb2.TripUpdate.StopTimeUpdate.SCHEDULED: continue
            if stu.HasField('arrival') and stu.arrival.HasField('delay'): delay = stu.arrival.delay
            elif stu.HasField('departure') and stu.departure.HasField('delay'): delay = stu.departure.delay
            else: continue
            sequence = stu.stop_sequence if stu.stop_sequence else i
            old = stops.get(sequence)
            if old is None or old[0] < name: stops[sequence] = (name, delay)
    if snapshots % 200 == 0: print('snapshots', snapshots, 'trips', len(trips), file=sys.stderr, flush=True)

print('snapshots', snapshots, 'sampled trip updates', entities, 'trips seen', len(seen), 'cancelled', len(cancelled), file=sys.stderr)

archive = zipfile.ZipFile(static_zip)
route_type = {}
with archive.open('routes.txt') as f:
    for row in csv.DictReader(io.TextIOWrapper(f, encoding='utf-8-sig')):
        route_type[row['route_id']] = basic_type(row['route_type'])
needed = {trip_id for (trip_id, _) in trips if trip_id not in route_of}
if needed:
    with archive.open('trips.txt') as f:
        for row in csv.DictReader(io.TextIOWrapper(f, encoding='utf-8-sig')):
            if row['trip_id'] in needed: route_of[row['trip_id']] = row['route_id']

written = 0
unmatched = 0
by_type = collections.defaultdict(list)
with open(output, 'w') as out:
    for (trip_id, start_date), stops in trips.items():
        if (trip_id, start_date) in cancelled or len(stops) < 2: continue
        t = route_type.get(route_of.get(trip_id))
        if t is None:
            unmatched += 1
            continue
        delays = [stops[s][1] for s in sorted(stops)]
        profile = []
        for p in range(POINTS):
            position = p / (POINTS - 1) * (len(delays) - 1)
            low = min(int(position), len(delays) - 2)
            fraction = position - low
            profile.append(int(round(delays[low] * (1 - fraction) + delays[low + 1] * fraction)))
        out.write(str(t) + ' ' + ' '.join(map(str, profile)) + '\n')
        by_type[t].append(max(0, max(profile)))
        written += 1

print('profiles written', written, 'without route type', unmatched)
names = {0: 'tram', 1: 'metro', 2: 'rail', 3: 'bus', 4: 'ferry', 6: 'gondola', 7: 'funicular'}
for t in sorted(by_type):
    values = sorted(by_type[t])
    n = len(values)
    print(names.get(t, t), 'trips', n, 'on time', round(100 * sum(v == 0 for v in values) / n, 1), '%',
          '>=3min', round(100 * sum(v >= 180 for v in values) / n, 1), '%', '>=10min', round(100 * sum(v >= 600 for v in values) / n, 1), '%',
          'mean max delay', round(sum(values) / n), 's', 'p50', values[n // 2], 'p90', values[int(n * 0.9)], 'p99', values[int(n * 0.99)], 'max', values[-1])
