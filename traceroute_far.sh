#!/bin/bash
# Traceroute to the farthest nodes in the mesh
# Usage: ./traceroute_far.sh [port] [min_hops]
# Example: ./traceroute_far.sh /dev/ttyACM0 5

PORT="${1:-/dev/ttyACM0}"
MIN_HOPS="${2:-5}"

echo "=== Mesh Network Edge Probe ==="
echo "Port: $PORT  Min hops: $MIN_HOPS"
echo ""

# Get node list and extract far nodes
meshtastic --port "$PORT" --info 2>/dev/null | python3 -c "
import sys, json, subprocess, time, math

# Parse the JSON between 'Nodes in mesh:' and 'Preferences:'
raw = sys.stdin.read()
start = raw.find('Nodes in mesh: ')
if start < 0:
    print('ERROR: Could not find node list')
    sys.exit(1)
start += len('Nodes in mesh: ')
end = raw.find('\nPreferences:', start)
if end < 0:
    end = raw.find('\n\n', start)
jtext = raw[start:end].strip()
nodes = json.loads(jtext)

# Find own position from my_info
my_lat, my_lon = None, None
for nid, n in nodes.items():
    dm = n.get('deviceMetrics', {})
    pos = n.get('position', {})
    # The first node is usually self (lowest hopsAway=0 with deviceMetrics)
    if n.get('hopsAway', 99) == 0 or 'isFavorite' in n:
        if pos.get('latitude') and pos.get('longitude'):
            if my_lat is None:
                # check if this looks like self (has isFavorite)
                if n.get('isFavorite'):
                    my_lat = pos['latitude']
                    my_lon = pos['longitude']

def haversine(lat1, lon1, lat2, lon2):
    R = 3959  # miles
    dlat = math.radians(lat2 - lat1)
    dlon = math.radians(lon2 - lon1)
    a = math.sin(dlat/2)**2 + math.cos(math.radians(lat1)) * math.cos(math.radians(lat2)) * math.sin(dlon/2)**2
    return R * 2 * math.asin(math.sqrt(a))

min_hops = int('$MIN_HOPS')

# Collect far nodes
far_nodes = []
for nid, n in nodes.items():
    hops = n.get('hopsAway', 0)
    if hops < min_hops:
        continue
    name = n.get('user', {}).get('longName', nid)
    pos = n.get('position', {})
    lat = pos.get('latitude', 0)
    lon = pos.get('longitude', 0)
    dist = 0
    if lat and lon and my_lat and my_lon:
        dist = haversine(my_lat, my_lon, lat, lon)
    far_nodes.append((hops, dist, name, nid, lat, lon))

far_nodes.sort(key=lambda x: (-x[0], -x[1]))

print(f'Found {len(far_nodes)} nodes at {min_hops}+ hops:')
print(f'{\"Hops\":>4s}  {\"Dist(mi)\":>8s}  {\"Name\":30s}  {\"ID\":14s}  Location')
print('-' * 90)
for hops, dist, name, nid, lat, lon in far_nodes:
    loc = f'{lat:.4f}, {lon:.4f}' if lat and lon else 'unknown'
    print(f'{hops:4d}  {dist:8.1f}  {name:30s}  {nid:14s}  {loc}')

print()
print('Starting traceroutes (this takes a while - ~30s per node)...')
print()

for hops, dist, name, nid, lat, lon in far_nodes:
    print(f'--- Traceroute to {name} ({nid}) [{hops} hops, {dist:.1f}mi] ---')
    sys.stdout.flush()
    try:
        result = subprocess.run(
            ['meshtastic', '--port', '$PORT', '--traceroute', nid],
            capture_output=True, text=True, timeout=120
        )
        output = result.stdout + result.stderr
        # Print traceroute results
        for line in output.split('\n'):
            line = line.strip()
            if line and ('route' in line.lower() or '->' in line or 'hop' in line.lower() or 'snr' in line.lower() or nid in line):
                print(f'  {line}')
        if result.returncode != 0:
            print(f'  (traceroute may have timed out)')
    except subprocess.TimeoutExpired:
        print(f'  TIMEOUT after 120s')
    except Exception as e:
        print(f'  ERROR: {e}')
    print()
    time.sleep(5)  # don't flood the mesh

print('=== Done ===')
"
